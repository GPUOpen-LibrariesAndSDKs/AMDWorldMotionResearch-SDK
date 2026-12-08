// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#include "DxrRenderer.h"
#include "../../include/TetCageAPI.h"
#include "../../utilities/DxrUtilities.h"
#include "../../utilities/RendererMath.h"
#include "Win32Util.h"

#include <dxcapi.h>
#include <d3d12shader.h>
#include <d3d12sdklayers.h>
#include <wincodec.h>
#include <objbase.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <climits>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstring>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <unordered_map>
#include <utility>

// Renderer architecture notes for maintainers:
//
// * The sample compares two complete animated representations: the existing
//   immutable consolidated tet-clipped draw stream and the original full source
//   mesh, GPU-skinned once per copy and reused by rasterization plus one
//   updateable full-object BLAS per copy.
// * buildStaticBlases() stores each non-empty mini-mesh as pRest - tet.v0Rest.
//   Those static mini-BLASes remain shared by every animated copy.
// * BuildInstanceDescsCS writes descriptors in the stable order
//       copyIndex * compactTetCount + compactTetIndex.
//   TetRasterVS computes the same index from SV_InstanceID and the owning compact
//   tet index stored in each static raster vertex. Raster and DXR therefore read
//   one deformation source of truth without duplicating affine matrices.
// * Current and previous bone arrays, skinned cage outputs, and TLAS descriptors
//   are all copy-major. Each copy uses a deterministic phase offset and a fixed
//   centered XZ-grid translation, applied once to its sampled bone matrices.
// * CPU skeletal sampling uses a persistent worker pool capped at the hardware-
//   thread count reported by std::thread::hardware_concurrency(). The calling
//   thread participates and object jobs are consumed from a shared queue.
// * BuildInstanceDescsCS also writes one inverse-transpose matrix per copy/tet.
//   Raster vertices reuse that GPU-local matrix instead of rebuilding cofactors.
// * The current tet path forces every non-empty tet to the affine path. A mixed
//   affine/direct implementation must allocate direct vertices and dynamic mini-BLASes
//   only for its active per-copy subset rather than multiplying all candidates.
// * Every renderer-visible buffer that can be copied is placed in a DEFAULT
//   heap. UPLOAD heaps are staging-only and are never bound as raster, compute,
//   DXR geometry, instance-descriptor, shader-table, or constant-buffer inputs.
// * Static mini-BLAS geometry is packed into shared GPU-local vertex/index
//   arenas. The consolidated raster geometry is still a duplicate representation
//   and must be removed or shared before final memory comparisons are published.
// * A direct-queue timestamp query heap records ordered GPU-stage boundaries.
//   The resolved readback is consumed only after the frame fence completes; the
//   on-screen HUD therefore displays the previous completed frame without adding
//   a GPU wait beyond the sample's existing serialized-frame policy.

using Microsoft::WRL::ComPtr;
using SampleMath::Affine3x4;
using SampleMath::Vec3;

namespace
{
using sample_utilities::dxr::bufferDesc;
using sample_utilities::dxr::heapProps;

using sample_utilities::renderer::isFiniteVec3;
using sample_utilities::renderer::transformPointCpu;
using sample_utilities::renderer::signedTetDeterminant;
using sample_utilities::renderer::minimumTetAltitudeOverMaximumEdge;
using sample_utilities::renderer::conservativeCpuQualityThreshold;
using sample_utilities::renderer::includePoint;
using sample_utilities::renderer::includePoints;
using sample_utilities::renderer::boundsCenter;
using sample_utilities::renderer::boundsRadiusAround;
using sample_utilities::renderer::Bounds3;

constexpr uint32_t BackBufferCount = 2u;
constexpr uint32_t OffscreenColorRtvIndex = BackBufferCount;
constexpr uint32_t ReceiverRtvIndex = BackBufferCount + 1u;
constexpr uint32_t OffscreenColorUavIndex = 0u;
constexpr uint32_t ReceiverSrvIndex = 1u;
constexpr uint32_t MaxNormalTextureDescriptors = 64u;
constexpr uint32_t NormalTriangleHasMap = 1u << 0u;
constexpr uint32_t NormalTriangleDoubleSided = 1u << 1u;

struct DecodedNormalMip
{
    uint32_t width = 0;
    uint32_t height = 0;
    std::vector<uint8_t> rgba;
};

uint8_t encodeNormalComponent(float value)
{
    const float encoded = std::max(0.0f, std::min(1.0f, value * 0.5f + 0.5f));
    return static_cast<uint8_t>(std::lround(encoded * 255.0f));
}

std::vector<DecodedNormalMip> buildNormalAwareMipChain(DecodedNormalMip base)
{
    if (base.width == 0u || base.height == 0u ||
        base.rgba.size() != static_cast<std::size_t>(base.width) * base.height * 4u)
    {
        throw std::runtime_error("Decoded normal image dimensions/data are invalid.");
    }

    std::vector<DecodedNormalMip> mips;
    mips.push_back(std::move(base));
    while (mips.back().width > 1u || mips.back().height > 1u)
    {
        const DecodedNormalMip& source = mips.back();
        DecodedNormalMip target;
        target.width = std::max(1u, source.width / 2u);
        target.height = std::max(1u, source.height / 2u);
        target.rgba.resize(
            static_cast<std::size_t>(target.width) * target.height * 4u);

        for (uint32_t y = 0u; y < target.height; ++y)
        {
            for (uint32_t x = 0u; x < target.width; ++x)
            {
                Vec3 sum = {};
                double totalWeight = 0.0;
                // D3D12 floors each next mip dimension.  A fixed 2x2 box
                // would therefore drop the last source row/column for NPOT
                // images (for example, 3 -> 1).  Integrate the complete
                // source footprint covered by this destination texel instead.
                // The intervals tile the whole periodic image exactly, so no
                // source texel is omitted and both tile boundaries remain
                // compatible with the authored repeat sampler.
                const double sourceX0 =
                    static_cast<double>(x) * source.width / target.width;
                const double sourceX1 =
                    static_cast<double>(x + 1u) * source.width / target.width;
                const double sourceY0 =
                    static_cast<double>(y) * source.height / target.height;
                const double sourceY1 =
                    static_cast<double>(y + 1u) * source.height / target.height;
                const uint32_t firstSourceX =
                    static_cast<uint32_t>(std::floor(sourceX0));
                const uint32_t lastSourceX =
                    std::min(
                        source.width - 1u,
                        static_cast<uint32_t>(std::ceil(sourceX1)) - 1u);
                const uint32_t firstSourceY =
                    static_cast<uint32_t>(std::floor(sourceY0));
                const uint32_t lastSourceY =
                    std::min(
                        source.height - 1u,
                        static_cast<uint32_t>(std::ceil(sourceY1)) - 1u);
                for (uint32_t sy = firstSourceY; sy <= lastSourceY; ++sy)
                {
                    const double overlapY = std::max(
                        0.0,
                        std::min(sourceY1, static_cast<double>(sy + 1u)) -
                            std::max(sourceY0, static_cast<double>(sy)));
                    for (uint32_t sx = firstSourceX; sx <= lastSourceX; ++sx)
                    {
                        const double overlapX = std::max(
                            0.0,
                            std::min(sourceX1, static_cast<double>(sx + 1u)) -
                                std::max(sourceX0, static_cast<double>(sx)));
                        const double weight = overlapX * overlapY;
                        const std::size_t sourceOffset =
                            (static_cast<std::size_t>(sy) * source.width + sx) * 4u;
                        sum.x += static_cast<float>(
                            (source.rgba[sourceOffset + 0u] / 255.0 * 2.0 - 1.0) *
                            weight);
                        sum.y += static_cast<float>(
                            (source.rgba[sourceOffset + 1u] / 255.0 * 2.0 - 1.0) *
                            weight);
                        sum.z += static_cast<float>(
                            (source.rgba[sourceOffset + 2u] / 255.0 * 2.0 - 1.0) *
                            weight);
                        totalWeight += weight;
                    }
                }
                if (totalWeight > 0.0)
                    sum = sum / static_cast<float>(totalWeight);
                Vec3 normal = SampleMath::normalize(sum);
                if (SampleMath::dot(normal, normal) <= 1.0e-20f)
                    normal = { 0.0f, 0.0f, 1.0f };
                const std::size_t targetOffset =
                    (static_cast<std::size_t>(y) * target.width + x) * 4u;
                target.rgba[targetOffset + 0u] = encodeNormalComponent(normal.x);
                target.rgba[targetOffset + 1u] = encodeNormalComponent(normal.y);
                target.rgba[targetOffset + 2u] = encodeNormalComponent(normal.z);
                target.rgba[targetOffset + 3u] = 255u;
            }
        }
        mips.push_back(std::move(target));
    }
    return mips;
}

DecodedNormalMip decodeNormalPngWithWic(const std::string& pathUtf8)
{
    ComPtr<IWICImagingFactory> factory;
    HRESULT result = CoCreateInstance(
        CLSID_WICImagingFactory2,
        nullptr,
        CLSCTX_INPROC_SERVER,
        IID_PPV_ARGS(&factory));
    if (FAILED(result))
    {
        result = CoCreateInstance(
            CLSID_WICImagingFactory,
            nullptr,
            CLSCTX_INPROC_SERVER,
            IID_PPV_ARGS(&factory));
    }
    throwIfFailed(result, "Create WIC imaging factory");

    const std::wstring path = std::filesystem::u8path(pathUtf8).wstring();
    ComPtr<IWICBitmapDecoder> decoder;
    throwIfFailed(
        factory->CreateDecoderFromFilename(
            path.c_str(),
            nullptr,
            GENERIC_READ,
            WICDecodeMetadataCacheOnLoad,
            &decoder),
        "WIC decode external normal-map PNG");
    GUID containerFormat = {};
    throwIfFailed(
        decoder->GetContainerFormat(&containerFormat),
        "WIC query normal-map container format");
    if (!IsEqualGUID(containerFormat, GUID_ContainerFormatPng))
        throw std::runtime_error("Referenced normal-map image is not a PNG container.");
    ComPtr<IWICBitmapFrameDecode> frame;
    throwIfFailed(decoder->GetFrame(0u, &frame), "WIC get normal-map frame");

    UINT width = 0u;
    UINT height = 0u;
    throwIfFailed(frame->GetSize(&width, &height), "WIC get normal-map dimensions");
    if (width == 0u || height == 0u)
        throw std::runtime_error("External normal-map PNG has zero dimensions.");

    ComPtr<IWICFormatConverter> converter;
    throwIfFailed(factory->CreateFormatConverter(&converter), "WIC create RGBA converter");
    throwIfFailed(
        converter->Initialize(
            frame.Get(),
            GUID_WICPixelFormat32bppRGBA,
            WICBitmapDitherTypeNone,
            nullptr,
            0.0,
            WICBitmapPaletteTypeCustom),
        "WIC convert normal-map PNG to linear RGBA8 bytes");

    DecodedNormalMip decoded;
    decoded.width = width;
    decoded.height = height;
    const uint64_t rowBytes = static_cast<uint64_t>(width) * 4ull;
    const uint64_t totalBytes = rowBytes * height;
    if (rowBytes > std::numeric_limits<UINT>::max() ||
        totalBytes > std::numeric_limits<UINT>::max())
    {
        throw std::runtime_error("External normal-map PNG exceeds WIC CopyPixels limits.");
    }
    decoded.rgba.resize(static_cast<std::size_t>(totalBytes));
    throwIfFailed(
        converter->CopyPixels(
            nullptr,
            static_cast<UINT>(rowBytes),
            static_cast<UINT>(totalBytes),
            decoded.rgba.data()),
        "WIC copy normal-map RGBA8 pixels");
    return decoded;
}

using sample_utilities::dxr::alignTo;

uint32_t checkedProductU32(uint32_t a, uint32_t b, const char* context)
{
    const uint64_t value = static_cast<uint64_t>(a) * static_cast<uint64_t>(b);
    if (value > static_cast<uint64_t>(std::numeric_limits<uint32_t>::max()))
        throw std::runtime_error(std::string(context) + " exceeds the uint32 range.");
    return static_cast<uint32_t>(value);
}

uint32_t stableHash32(uint32_t value)
{
    value ^= value >> 16u;
    value *= 0x7feb352du;
    value ^= value >> 15u;
    value *= 0x846ca68bu;
    value ^= value >> 16u;
    return value;
}

float stableUnitFloat(uint32_t value)
{
    // Use 24 bits so the conversion is exactly representable by float.
    return static_cast<float>(stableHash32(value) & 0x00ffffffu) / 16777216.0f;
}

std::array<uint8_t, 7> hudGlyphRows(char input)
{
    const char c = static_cast<char>(std::toupper(static_cast<unsigned char>(input)));
    switch (c)
    {
    case 'A': return { 14, 17, 17, 31, 17, 17, 17 };
    case 'B': return { 30, 17, 17, 30, 17, 17, 30 };
    case 'C': return { 14, 17, 16, 16, 16, 17, 14 };
    case 'D': return { 30, 17, 17, 17, 17, 17, 30 };
    case 'E': return { 31, 16, 16, 30, 16, 16, 31 };
    case 'F': return { 31, 16, 16, 30, 16, 16, 16 };
    case 'G': return { 14, 17, 16, 23, 17, 17, 15 };
    case 'H': return { 17, 17, 17, 31, 17, 17, 17 };
    case 'I': return { 14, 4, 4, 4, 4, 4, 14 };
    case 'J': return { 1, 1, 1, 1, 17, 17, 14 };
    case 'K': return { 17, 18, 20, 24, 20, 18, 17 };
    case 'L': return { 16, 16, 16, 16, 16, 16, 31 };
    case 'M': return { 17, 27, 21, 21, 17, 17, 17 };
    case 'N': return { 17, 25, 21, 19, 17, 17, 17 };
    case 'O': return { 14, 17, 17, 17, 17, 17, 14 };
    case 'P': return { 30, 17, 17, 30, 16, 16, 16 };
    case 'Q': return { 14, 17, 17, 17, 21, 18, 13 };
    case 'R': return { 30, 17, 17, 30, 20, 18, 17 };
    case 'S': return { 15, 16, 16, 14, 1, 1, 30 };
    case 'T': return { 31, 4, 4, 4, 4, 4, 4 };
    case 'U': return { 17, 17, 17, 17, 17, 17, 14 };
    case 'V': return { 17, 17, 17, 17, 17, 10, 4 };
    case 'W': return { 17, 17, 17, 21, 21, 21, 10 };
    case 'X': return { 17, 17, 10, 4, 10, 17, 17 };
    case 'Y': return { 17, 17, 10, 4, 4, 4, 4 };
    case 'Z': return { 31, 1, 2, 4, 8, 16, 31 };
    case '0': return { 14, 17, 19, 21, 25, 17, 14 };
    case '1': return { 4, 12, 4, 4, 4, 4, 14 };
    case '2': return { 14, 17, 1, 2, 4, 8, 31 };
    case '3': return { 30, 1, 1, 14, 1, 1, 30 };
    case '4': return { 2, 6, 10, 18, 31, 2, 2 };
    case '5': return { 31, 16, 16, 30, 1, 1, 30 };
    case '6': return { 14, 16, 16, 30, 17, 17, 14 };
    case '7': return { 31, 1, 2, 4, 8, 8, 8 };
    case '8': return { 14, 17, 17, 14, 17, 17, 14 };
    case '9': return { 14, 17, 17, 15, 1, 1, 14 };
    case ':': return { 0, 4, 4, 0, 4, 4, 0 };
    case '.': return { 0, 0, 0, 0, 0, 4, 4 };
    case ',': return { 0, 0, 0, 0, 4, 4, 8 };
    case '/': return { 1, 2, 2, 4, 8, 8, 16 };
    case '-': return { 0, 0, 0, 31, 0, 0, 0 };
    case '+': return { 0, 4, 4, 31, 4, 4, 0 };
    case '=': return { 0, 0, 31, 0, 31, 0, 0 };
    case '(': return { 2, 4, 8, 8, 8, 4, 2 };
    case ')': return { 8, 4, 2, 2, 2, 4, 8 };
    case '%': return { 17, 2, 4, 8, 16, 0, 17 };
    case '[': return { 14, 8, 8, 8, 8, 8, 14 };
    case ']': return { 14, 2, 2, 2, 2, 2, 14 };
    case '_': return { 0, 0, 0, 0, 0, 0, 31 };
    case ' ': return { 0, 0, 0, 0, 0, 0, 0 };
    default: return { 14, 17, 1, 2, 4, 0, 4 };
    }
}

std::pair<uint32_t, uint32_t> packHudGlyphBits(char c)
{
    const std::array<uint8_t, 7> rows = hudGlyphRows(c);
    uint32_t low = 0;
    uint32_t high = 0;
    for (uint32_t y = 0; y < 7u; ++y)
    {
        for (uint32_t x = 0; x < 5u; ++x)
        {
            if ((rows[y] & (1u << (4u - x))) == 0u)
                continue;
            const uint32_t bitIndex = y * 5u + x;
            if (bitIndex < 32u)
                low |= 1u << bitIndex;
            else
                high |= 1u << (bitIndex - 32u);
        }
    }
    return { low, high };
}

uint32_t packRgba8(uint8_t r, uint8_t g, uint8_t b, uint8_t a)
{
    return static_cast<uint32_t>(r) |
        (static_cast<uint32_t>(g) << 8u) |
        (static_cast<uint32_t>(b) << 16u) |
        (static_cast<uint32_t>(a) << 24u);
}

uint8_t packUnorm8(float value)
{
    const float clamped = std::max(0.0f, std::min(1.0f, value));
    return static_cast<uint8_t>(std::lround(clamped * 255.0f));
}

uint32_t packLinearColorRgba8(const GltfSkinning::LinearColor& color)
{
    return packRgba8(
        packUnorm8(color.r),
        packUnorm8(color.g),
        packUnorm8(color.b),
        packUnorm8(color.a));
}

GltfSkinning::LinearColor multiplyColor(
    const GltfSkinning::LinearColor& a,
    const GltfSkinning::LinearColor& b)
{
    return { a.r * b.r, a.g * b.g, a.b * b.b, a.a * b.a };
}

struct BarycentricResult
{
    double weight[3] = { 1.0, 0.0, 0.0 };
    double reconstructionError = 0.0;
    double outsideAmount = 0.0;
};

// The clipped surface is generated and serialized through float-valued geometry.
// Very small or highly slender source triangles can therefore accumulate a few
// extra ulps while being clipped, written to OBJ, and loaded again.  The strict
// threshold is retained as a diagnostic, while the accepted threshold remains
// small enough to catch a genuinely incorrect `st` source-triangle mapping.
constexpr double kStrictSourcePositionRelativeTolerance = 2.0e-4;
constexpr double kAcceptedSourcePositionRelativeTolerance = 1.0e-3;
constexpr double kStrictSourcePositionAbsoluteTolerance = 1.0e-6;
constexpr double kAcceptedSourcePositionAbsoluteTolerance = 2.0e-6;
constexpr double kStrictSourceBarycentricOutsideTolerance = 2.0e-3;
constexpr double kAcceptedSourceBarycentricOutsideTolerance = 5.0e-3;

BarycentricResult projectedBarycentrics(
    const Vec3& point,
    const std::array<Vec3, 3>& triangle)
{
    const double ax = triangle[0].x;
    const double ay = triangle[0].y;
    const double az = triangle[0].z;
    const double v0x = static_cast<double>(triangle[1].x) - ax;
    const double v0y = static_cast<double>(triangle[1].y) - ay;
    const double v0z = static_cast<double>(triangle[1].z) - az;
    const double v1x = static_cast<double>(triangle[2].x) - ax;
    const double v1y = static_cast<double>(triangle[2].y) - ay;
    const double v1z = static_cast<double>(triangle[2].z) - az;
    const double v2x = static_cast<double>(point.x) - ax;
    const double v2y = static_cast<double>(point.y) - ay;
    const double v2z = static_cast<double>(point.z) - az;

    const double d00 = v0x * v0x + v0y * v0y + v0z * v0z;
    const double d01 = v0x * v1x + v0y * v1y + v0z * v1z;
    const double d11 = v1x * v1x + v1y * v1y + v1z * v1z;
    const double d20 = v2x * v0x + v2y * v0y + v2z * v0z;
    const double d21 = v2x * v1x + v2y * v1y + v2z * v1z;
    const double denominator = d00 * d11 - d01 * d01;
    const double scale = std::max({ d00, d11, 1.0 });
    if (!std::isfinite(denominator) || std::abs(denominator) <= scale * scale * 1.0e-24)
        throw std::runtime_error("Source triangle is degenerate while reconstructing GLB color.");

    const double raw1 = (d11 * d20 - d01 * d21) / denominator;
    const double raw2 = (d00 * d21 - d01 * d20) / denominator;
    const double raw0 = 1.0 - raw1 - raw2;
    if (!std::isfinite(raw0) || !std::isfinite(raw1) || !std::isfinite(raw2))
        throw std::runtime_error("Non-finite source-triangle barycentric coordinates.");

    BarycentricResult result;
    result.outsideAmount = std::max({ -raw0, -raw1, -raw2, raw0 - 1.0, raw1 - 1.0, raw2 - 1.0, 0.0 });
    result.weight[0] = std::max(0.0, raw0);
    result.weight[1] = std::max(0.0, raw1);
    result.weight[2] = std::max(0.0, raw2);
    const double sum = result.weight[0] + result.weight[1] + result.weight[2];
    if (!(sum > 1.0e-30))
        throw std::runtime_error("Source-triangle barycentric coordinates collapsed after clamping.");
    for (double& value : result.weight) value /= sum;

    const double rx = ax + result.weight[1] * v0x + result.weight[2] * v1x;
    const double ry = ay + result.weight[1] * v0y + result.weight[2] * v1y;
    const double rz = az + result.weight[1] * v0z + result.weight[2] * v1z;
    const double ex = static_cast<double>(point.x) - rx;
    const double ey = static_cast<double>(point.y) - ry;
    const double ez = static_cast<double>(point.z) - rz;
    result.reconstructionError = std::sqrt(ex * ex + ey * ey + ez * ez);
    return result;
}

std::string formatHudCount(uint64_t value)
{
    std::string digits = std::to_string(value);
    for (std::size_t position = digits.size(); position > 3u; position -= 3u)
        digits.insert(position - 3u, 1u, ',');
    return digits;
}

uint32_t reportedHardwareThreadLimit()
{
    const uint32_t reported = std::thread::hardware_concurrency();
    return reported != 0u ? reported : 1u;
}

uint32_t normalizedWorkerCount(uint32_t requestedThreadCount, std::size_t itemCount)
{
    if (itemCount <= 1u)
        return 1u;

    const uint32_t hardwareLimit = reportedHardwareThreadLimit();
    const uint32_t requestedMaximum = requestedThreadCount != 0u
        ? requestedThreadCount
        : hardwareLimit;
    const uint32_t hardwareCappedMaximum = std::max(
        1u,
        std::min(requestedMaximum, hardwareLimit));

    // Avoid activating dozens of workers for the common few-hundred-vertex/
    // few-hundred-tet case while still scaling to large cages. Explicit thread
    // counts are capped at the machine's reported hardware-thread count.
    constexpr std::size_t MinimumItemsPerWorker = 128u;
    const std::size_t workLimitedWorkerCount = std::max<std::size_t>(
        1u,
        (itemCount + MinimumItemsPerWorker - 1u) / MinimumItemsPerWorker);
    return static_cast<uint32_t>(std::min<std::size_t>(
        hardwareCappedMaximum,
        workLimitedWorkerCount));
}

using sample_utilities::dxr::transitionBarrier;

using sample_utilities::dxr::uavBarrier;

using sample_utilities::dxr::alignedAccelerationStructureBytes;

using sample_utilities::dxr::validateAccelerationPrebuildInfo;

using sample_utilities::dxr::requiredInitialBuildScratchBytes;

using sample_utilities::dxr::requiredBuildOrUpdateScratchBytes;

ComPtr<IDxcBlob> compileDxrLibrary(const std::wstring& filePath)
{
    ComPtr<IDxcUtils> utils;
    ComPtr<IDxcCompiler3> compiler;
    throwIfFailed(DxcCreateInstance(CLSID_DxcUtils, IID_PPV_ARGS(&utils)), "DxcCreateInstance(CLSID_DxcUtils)");
    throwIfFailed(DxcCreateInstance(CLSID_DxcCompiler, IID_PPV_ARGS(&compiler)), "DxcCreateInstance(CLSID_DxcCompiler)");

    ComPtr<IDxcBlobEncoding> source;
    throwIfFailed(utils->LoadFile(filePath.c_str(), nullptr, &source), "DXC LoadFile");
    ComPtr<IDxcIncludeHandler> includeHandler;
    throwIfFailed(
        utils->CreateDefaultIncludeHandler(includeHandler.GetAddressOf()),
        "DXC CreateDefaultIncludeHandler");

    DxcBuffer sourceBuffer = {};
    sourceBuffer.Ptr = source->GetBufferPointer();
    sourceBuffer.Size = source->GetBufferSize();
    sourceBuffer.Encoding = DXC_CP_UTF8;

    std::vector<LPCWSTR> args;
    args.push_back(filePath.c_str());
    args.push_back(L"-T");
    args.push_back(L"lib_6_3");
    args.push_back(L"-HV");
    args.push_back(L"2021");
    const std::wstring includeDirectory =
        std::filesystem::path(filePath).parent_path().wstring();
    if (!includeDirectory.empty())
    {
        args.push_back(L"-I");
        args.push_back(includeDirectory.c_str());
    }
#if defined(_DEBUG)
    args.push_back(L"-Zi");
    args.push_back(L"-Qembed_debug");
#else
    args.push_back(L"-O3");
#endif

    ComPtr<IDxcResult> result;
    throwIfFailed(compiler->Compile(&sourceBuffer, args.data(), static_cast<uint32_t>(args.size()), includeHandler.Get(), IID_PPV_ARGS(&result)), "DXC Compile");

    ComPtr<IDxcBlobUtf8> errors;
    result->GetOutput(DXC_OUT_ERRORS, IID_PPV_ARGS(&errors), nullptr);
    if (errors && errors->GetStringLength() > 0)
        OutputDebugStringA(errors->GetStringPointer());

    HRESULT status = S_OK;
    throwIfFailed(result->GetStatus(&status), "DXC GetStatus");
    if (FAILED(status))
    {
        std::string message = errors ? errors->GetStringPointer() : "DXC failed without diagnostics.";
        throw std::runtime_error(message);
    }

    ComPtr<IDxcBlob> dxil;
    throwIfFailed(result->GetOutput(DXC_OUT_OBJECT, IID_PPV_ARGS(&dxil), nullptr), "DXC GetOutput(DXIL)");
    return dxil;
}

ComPtr<IDxcBlob> compileComputeShader(const std::wstring& filePath, const wchar_t* entryPoint)
{
    ComPtr<IDxcUtils> utils;
    ComPtr<IDxcCompiler3> compiler;
    throwIfFailed(DxcCreateInstance(CLSID_DxcUtils, IID_PPV_ARGS(&utils)), "DxcCreateInstance(CLSID_DxcUtils)");
    throwIfFailed(DxcCreateInstance(CLSID_DxcCompiler, IID_PPV_ARGS(&compiler)), "DxcCreateInstance(CLSID_DxcCompiler)");

    ComPtr<IDxcBlobEncoding> source;
    throwIfFailed(utils->LoadFile(filePath.c_str(), nullptr, &source), "DXC LoadFile(compute)");
    ComPtr<IDxcIncludeHandler> includeHandler;
    throwIfFailed(
        utils->CreateDefaultIncludeHandler(includeHandler.GetAddressOf()),
        "DXC CreateDefaultIncludeHandler(compute)");

    DxcBuffer sourceBuffer = {};
    sourceBuffer.Ptr = source->GetBufferPointer();
    sourceBuffer.Size = source->GetBufferSize();
    sourceBuffer.Encoding = DXC_CP_UTF8;

    std::vector<LPCWSTR> args;
    args.push_back(filePath.c_str());
    args.push_back(L"-E");
    args.push_back(entryPoint);
    args.push_back(L"-T");
    args.push_back(L"cs_6_0");
    args.push_back(L"-HV");
    args.push_back(L"2021");
    const std::wstring includeDirectory =
        std::filesystem::path(filePath).parent_path().wstring();
    if (!includeDirectory.empty())
    {
        args.push_back(L"-I");
        args.push_back(includeDirectory.c_str());
    }
#if defined(_DEBUG)
    args.push_back(L"-Zi");
    args.push_back(L"-Qembed_debug");
#else
    args.push_back(L"-O3");
#endif

    ComPtr<IDxcResult> result;
    throwIfFailed(compiler->Compile(&sourceBuffer, args.data(), static_cast<uint32_t>(args.size()), includeHandler.Get(), IID_PPV_ARGS(&result)), "DXC Compile(compute)");

    ComPtr<IDxcBlobUtf8> errors;
    result->GetOutput(DXC_OUT_ERRORS, IID_PPV_ARGS(&errors), nullptr);
    if (errors && errors->GetStringLength() > 0)
        OutputDebugStringA(errors->GetStringPointer());

    HRESULT status = S_OK;
    throwIfFailed(result->GetStatus(&status), "DXC GetStatus(compute)");
    if (FAILED(status))
    {
        std::string message = errors ? errors->GetStringPointer() : "DXC compute shader compilation failed without diagnostics.";
        throw std::runtime_error(message);
    }

    ComPtr<IDxcBlob> dxil;
    throwIfFailed(result->GetOutput(DXC_OUT_OBJECT, IID_PPV_ARGS(&dxil), nullptr), "DXC GetOutput(compute DXIL)");
    return dxil;
}

ComPtr<IDxcBlob> compileGraphicsShader(
    const std::wstring& filePath,
    const wchar_t* entryPoint,
    const wchar_t* targetProfile,
    bool skinnedTetNormals = false)
{
    ComPtr<IDxcUtils> utils;
    ComPtr<IDxcCompiler3> compiler;
    throwIfFailed(
        DxcCreateInstance(CLSID_DxcUtils, IID_PPV_ARGS(&utils)),
        "DxcCreateInstance(CLSID_DxcUtils graphics)");
    throwIfFailed(
        DxcCreateInstance(CLSID_DxcCompiler, IID_PPV_ARGS(&compiler)),
        "DxcCreateInstance(CLSID_DxcCompiler graphics)");

    ComPtr<IDxcBlobEncoding> source;
    throwIfFailed(
        utils->LoadFile(filePath.c_str(), nullptr, &source),
        "DXC LoadFile(graphics)");
    ComPtr<IDxcIncludeHandler> includeHandler;
    throwIfFailed(
        utils->CreateDefaultIncludeHandler(includeHandler.GetAddressOf()),
        "DXC CreateDefaultIncludeHandler(graphics)");

    DxcBuffer sourceBuffer = {};
    sourceBuffer.Ptr = source->GetBufferPointer();
    sourceBuffer.Size = source->GetBufferSize();
    sourceBuffer.Encoding = DXC_CP_UTF8;

    std::vector<LPCWSTR> args;
    args.push_back(filePath.c_str());
    args.push_back(L"-E");
    args.push_back(entryPoint);
    args.push_back(L"-T");
    args.push_back(targetProfile);
    if (skinnedTetNormals)
    {
        args.push_back(L"-D");
        args.push_back(L"TET_SKINNED_NORMALS=1");
    }
    args.push_back(L"-HV");
    args.push_back(L"2021");
    const std::wstring includeDirectory =
        std::filesystem::path(filePath).parent_path().wstring();
    if (!includeDirectory.empty())
    {
        args.push_back(L"-I");
        args.push_back(includeDirectory.c_str());
    }
#if defined(_DEBUG)
    args.push_back(L"-Zi");
    args.push_back(L"-Qembed_debug");
#else
    args.push_back(L"-O3");
#endif

    ComPtr<IDxcResult> result;
    throwIfFailed(
        compiler->Compile(
            &sourceBuffer,
            args.data(),
            static_cast<uint32_t>(args.size()),
            includeHandler.Get(),
            IID_PPV_ARGS(&result)),
        "DXC Compile(graphics)");

    ComPtr<IDxcBlobUtf8> errors;
    result->GetOutput(DXC_OUT_ERRORS, IID_PPV_ARGS(&errors), nullptr);
    if (errors && errors->GetStringLength() > 0)
        OutputDebugStringA(errors->GetStringPointer());

    HRESULT status = S_OK;
    throwIfFailed(result->GetStatus(&status), "DXC GetStatus(graphics)");
    if (FAILED(status))
    {
        std::string message = errors
            ? errors->GetStringPointer()
            : "DXC graphics shader compilation failed without diagnostics.";
        throw std::runtime_error(message);
    }

    ComPtr<IDxcBlob> dxil;
    throwIfFailed(
        result->GetOutput(DXC_OUT_OBJECT, IID_PPV_ARGS(&dxil), nullptr),
        "DXC GetOutput(graphics DXIL)");
    return dxil;
}

std::wstring executableDirectory()
{
    wchar_t path[MAX_PATH] = {};
    const DWORD len = GetModuleFileNameW(nullptr, path, MAX_PATH);
    std::wstring s(path, path + len);
    const std::size_t slash = s.find_last_of(L"\\/");
    return slash == std::wstring::npos ? L"." : s.substr(0, slash);
}

bool fileExists(const std::wstring& path)
{
    const DWORD attrs = GetFileAttributesW(path.c_str());
    return attrs != INVALID_FILE_ATTRIBUTES && !(attrs & FILE_ATTRIBUTE_DIRECTORY);
}

}

DxrRenderer::DxrRenderer(
    HWND hwnd,
    const SampleConfig& config,
    TetCageScene scene,
    StartupProgressCallback startupProgress)
    : m_config(config),
      m_scene(std::move(scene)),
      m_hwnd(hwnd),
      m_startupProgress(std::move(startupProgress)),
      m_paused(config.pause)
{
    reportStartupProgress(0.00f, "Preparing renderer configuration");
    m_startTime = std::chrono::steady_clock::now();
    m_lastFrameTime = m_startTime;
    m_gpuTimingHudVisible = m_config.gpuTimingHud;
    m_renderRepresentation = m_config.startFullMeshMode
        ? RenderRepresentation::FullSkinnedMesh
        : RenderRepresentation::TetAnimated;

    m_copyCount = std::max(1u, m_config.instanceCount);
    m_gridColumns = std::max(1u, m_config.instanceGridColumns);
    m_gridRows = std::max(1u, m_config.instanceGridRows);
    const uint64_t gridCapacity =
        static_cast<uint64_t>(m_gridColumns) * static_cast<uint64_t>(m_gridRows);
    if (gridCapacity < m_copyCount)
        throw std::runtime_error("The configured instance grid cannot contain every animated copy.");

    // The current comparison deliberately fixes every non-empty tet to the affine path.
    // This validates copy-major descriptor generation and one instanced raster
    // draw without multiplying direct-vertex arenas or dynamic mini-BLASes.

    reportStartupProgress(0.02f, "Fitting the initial camera and instance grid");
    initializeCameraFit();

    reportStartupProgress(0.04f, "Creating the D3D12/DXR device");
    createDeviceObjects(hwnd);
    reportStartupProgress(0.09f, "Creating command queues, allocators, and fences");
    createCommandObjects();
    reportStartupProgress(0.12f, "Creating the presentation swap chain");
    createSwapChain(hwnd);
    reportStartupProgress(0.15f, "Creating descriptor heaps");
    createDescriptorHeaps();
    reportStartupProgress(0.18f, "Decoding and uploading normal maps");
    createNormalMapResources();
    reportStartupProgress(0.27f, "Creating back buffers and offscreen render targets");
    createBackBufferRtvs();
    createOffscreenTargets();
    reportStartupProgress(0.32f, "Creating depth and camera resources");
    createDepthTexture();
    createCameraBuffer();
    reportStartupProgress(0.36f, "Creating GPU timing queries and readback resources");
    createGpuTimingResources();
    reportStartupProgress(0.40f, "Creating the GPU timing HUD resources");
    createGpuTimingHudResources();
    reportStartupProgress(0.43f, "Compiling the GPU timing HUD pipeline");
    createGpuTimingHudPipeline();
    if (m_scene.hasSkeletalPlayback())
    {
        reportStartupProgress(0.46f, "Compiling the GPU cage-animation pipeline");
        createGpuCageUpdatePipeline();
    }
    reportStartupProgress(0.50f, "Building static clipped-fragment BLASes");
    buildStaticBlases();
    reportStartupProgress(0.65f, "Building the consolidated tet raster geometry");
    createTetRasterGeometry();
    reportStartupProgress(0.70f, "Creating ground-plane geometry");
    createGroundGeometry();
    reportStartupProgress(0.72f, "Compiling the tet raster pipeline");
    createTetRasterPipeline();
    if (m_scene.hasSkeletalPlayback() &&
        m_scene.skinningAsset.hasRenderableMesh())
    {
        reportStartupProgress(0.76f, "Compiling full-mesh skinning and raster pipelines");
        createFullMeshPipeline();
    }
    reportStartupProgress(0.79f, "Compiling the DXR hard-shadow pipeline");
    createRaytracingPipeline();
    reportStartupProgress(0.83f, "Creating the DXR shader table");
    createShaderTable();
    if (m_scene.hasSkeletalPlayback())
    {
        reportStartupProgress(0.86f, "Creating GPU cage-animation resources");
        createGpuCageUpdateResources();
        if (m_scene.skinningAsset.hasRenderableMesh())
        {
            reportStartupProgress(0.91f, "Building full-mesh resources and updateable BLASes");
            createFullMeshResourcesAndBlases();
        }
    }
    else
    {
        reportStartupProgress(0.91f, "Creating default cage-motion and shadow resources");
        createDefaultRaytracingBoneBuffer();
        createDefaultCageMotionResources();
    }

    if (skinnedTetNormalsEnabled() && (!fullMeshModeAvailable() || !m_tetSourceNormalBindings.resource || !m_fullMeshNormalsSkinPso))
        throw std::runtime_error("--tet-normal-mode skinned requires a renderable animated GLB and source-normal resources.");
    std::cout << "Tet shading normals: " << (skinnedTetNormalsEnabled() ? "source-skinned interpolated normals/tangents" : "affine inverse-transpose") << '\n';
    if (m_config.startFullMeshMode && !fullMeshModeAvailable())
    {
        throw std::runtime_error(
            "--mode full requires an animated GLB/GLTF with a renderable skinned source mesh.");
    }

    std::cout
        << "Tet raster benchmark: tet/full representation toggle, self-shadows, animated copies="
        << m_copyCount << " on " << m_gridColumns << "x" << m_gridRows
        << ", active mode=" << activeRenderRepresentationName()
        << ", affine tets only. Shared static mini-BLASes=" << m_blases.size()
        << ", full-object BLASes=" << m_fullMeshBlases.size()
        << ", TLAS instances=" << m_totalTetInstanceCount
        << ", ground Y=" << m_groundY
        << ", ground size=" << (m_groundHalfExtent * 2.0f)
        << ", shadow dispatch=" << m_config.width << "x" << m_config.height
        << ", raster vertices=" << m_tetRasterVertexCount
        << ", raster triangles=" << (m_tetRasterIndexCount / 3u)
        << ", GPU-local raster bytes=" << m_tetRasterGeometryBytes
        << ", full source vertices=" << m_fullMeshVertexCount
        << ", full source triangles=" << (m_fullMeshIndexCount / 3u)
        << ", GPU-local mini-mesh source bytes="
        << m_staticMiniMeshGeometryBytes
        << ", independent phases="
        << (m_config.independentAnimationPhases ? "yes" : "no")
        << ", CPU task concurrency="
        << (m_poseSamplingWorkers ? m_poseSamplingWorkers->workerCount() : 0u)
        << ", affine descriptors+normal transforms=GPU BuildInstanceDescsCS"
        << ", GPU timestamp frequency=" << m_gpuTimestampFrequency
        << " Hz, HUD=" << (m_gpuTimingHudVisible ? "visible" : "hidden")
        << "\n";

    reportStartupProgress(
        1.00f,
        "Renderer resources are ready; preparing the first presented frame");
    // Keep the startup callback through the first update/present. That frame
    // performs the initial TLAS work and a serialized frame-fence wait, so the
    // startup overlay must remain responsive until it has actually completed.
}

void DxrRenderer::reportStartupProgress(
    float fraction,
    const std::string& status)
{
    if (!m_startupProgress)
        return;
    if (!std::isfinite(fraction))
        fraction = m_lastStartupProgress;
    fraction = std::max(m_lastStartupProgress, std::min(1.0f, fraction));
    m_lastStartupProgress = fraction;
    m_startupProgress(fraction, status);
}

void DxrRenderer::finishStartupProgress()
{
    // Called by the Win32 front end only after a presented frame matches the
    // latest client size and a final ready-state message pump stayed stable.
    m_startupProgress = StartupProgressCallback{};
}

DxrRenderer::~DxrRenderer()
{
    // A startup cancellation may unwind the constructor or first frame after
    // its HWND has already been destroyed. Never call the UI callback from a
    // destructor-side drain.
    m_startupProgress = StartupProgressCallback{};
    // Pose jobs are synchronous, so the workers are idle here. Stop them before
    // any renderer-owned animation data begins member destruction.
    m_poseSamplingWorkers.reset();
    if (m_device) waitForGpu();
}

bool DxrRenderer::skinnedTetNormalsEnabled() const
{
    return m_config.tetNormalMode == TetNormalMode::Skinned;
}

bool DxrRenderer::hasSkinnedNormalSource() const
{
    return m_scene.hasSkeletalPlayback() && m_scene.skinningAsset.hasRenderableMesh();
}

const char* DxrRenderer::activeTetNormalModeName() const
{
    return skinnedTetNormalsEnabled() ? "source-skinned interpolated normals" : "tet-animated normals";
}

bool DxrRenderer::canSwitchTetNormals() const
{
    return m_tetRasterSkinnedNormalsPso && m_tetSourceNormalBindings.resource && m_fullMeshNormalsSkinPso;
}

void DxrRenderer::toggleTetNormalMode()
{
    if (!canSwitchTetNormals())
    {
        std::cout << "Normal switching is unavailable; provide the matching animated GLB/GLTF.\n";
        return;
    }
    m_config.tetNormalMode = skinnedTetNormalsEnabled() ? TetNormalMode::Affine : TetNormalMode::Skinned;
    // Both immutable PSOs/bindings are prepared at startup. No geometry, pose,
    // animation clock or GPU resource is rebuilt when the user presses N.
    resetGpuTimingHistory();
    std::cout << "Tet shading: " << activeTetNormalModeName() << '\n';
}

bool DxrRenderer::fullMeshModeAvailable() const
{
    return m_scene.hasSkeletalPlayback() &&
        m_scene.skinningAsset.hasRenderableMesh() &&
        m_fullMeshRasterPso && m_fullMeshSkinPso &&
        m_fullRestTangents.resource &&
        m_fullSkinnedTangents.resource &&
        m_fullNormalTriangles.resource &&
        !m_fullMeshBlases.empty();
}

const char* DxrRenderer::activeRenderRepresentationName() const
{
    return fullMeshModeActive() ? "full-skinned mesh" : "tet-animated";
}

void DxrRenderer::toggleRenderRepresentation()
{
    if (!fullMeshModeAvailable())
    {
        std::cout << "Full-skinned-mesh mode is unavailable; provide an animated GLB/GLTF with a renderable skinned mesh.\n";
        return;
    }

    m_renderRepresentation = fullMeshModeActive()
        ? RenderRepresentation::TetAnimated
        : RenderRepresentation::FullSkinnedMesh;
    resetGpuTimingHistory();
    std::cout << "Active rendering representation: "
              << activeRenderRepresentationName() << "\n";
}

void DxrRenderer::resetGpuTimingHistory()
{
    m_gpuTimingLatestMs.fill(0.0);
    m_gpuTimingAverageMs.fill(0.0);
    m_gpuTimingP95Ms.fill(0.0);
    for (auto& stageHistory : m_gpuTimingHistoryMs)
        stageHistory.fill(0.0);
    m_gpuTimingHistoryCount = 0u;
    m_gpuTimingHistoryCursor = 0u;
    m_gpuTimingValidFrameCount = 0u;
    m_gpuTimestampFrameValid.fill(false);
}

void DxrRenderer::createDeviceObjects(HWND hwnd)
{
    (void)hwnd;
#if defined(_DEBUG)
    ComPtr<ID3D12Debug> debug;
    if (SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(&debug)))) debug->EnableDebugLayer();
#endif

    UINT factoryFlags = 0;
#if defined(_DEBUG)
    factoryFlags |= DXGI_CREATE_FACTORY_DEBUG;
#endif
    throwIfFailed(CreateDXGIFactory2(factoryFlags, IID_PPV_ARGS(&m_factory)), "CreateDXGIFactory2");

    ComPtr<IDXGIAdapter1> adapter;
    for (UINT i = 0; m_factory->EnumAdapterByGpuPreference(i, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE, IID_PPV_ARGS(&adapter)) != DXGI_ERROR_NOT_FOUND; ++i)
    {
        DXGI_ADAPTER_DESC1 desc = {};
        adapter->GetDesc1(&desc);
        if (desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) continue;
        if (SUCCEEDED(D3D12CreateDevice(adapter.Get(), D3D_FEATURE_LEVEL_12_1, IID_PPV_ARGS(&m_device)))) break;
    }
    if (!m_device) throw std::runtime_error("No hardware D3D12 device with feature level 12_1 was found.");

    D3D12_FEATURE_DATA_D3D12_OPTIONS5 options5 = {};
    throwIfFailed(m_device->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS5, &options5, sizeof(options5)), "CheckFeatureSupport(D3D12_OPTIONS5)");
    if (options5.RaytracingTier < D3D12_RAYTRACING_TIER_1_0)
        throw std::runtime_error("The selected adapter does not expose DXR tier 1.0.");

    D3D12_FEATURE_DATA_FORMAT_SUPPORT colorFormatSupport = {};
    colorFormatSupport.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    throwIfFailed(
        m_device->CheckFeatureSupport(
            D3D12_FEATURE_FORMAT_SUPPORT,
            &colorFormatSupport,
            sizeof(colorFormatSupport)),
        "CheckFeatureSupport(R8G8B8A8_UNORM)");
    const UINT requiredUavSupport =
        static_cast<UINT>(D3D12_FORMAT_SUPPORT2_UAV_TYPED_LOAD) |
        static_cast<UINT>(D3D12_FORMAT_SUPPORT2_UAV_TYPED_STORE);
    if ((static_cast<UINT>(colorFormatSupport.Support2) & requiredUavSupport) !=
        requiredUavSupport)
    {
        throw std::runtime_error(
            "The selected adapter cannot perform typed UAV loads and stores on "
            "DXGI_FORMAT_R8G8B8A8_UNORM, which the in-place shadow pass requires.");
    }
}

void DxrRenderer::createCommandObjects()
{
    D3D12_COMMAND_QUEUE_DESC q = {};
    q.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
    throwIfFailed(m_device->CreateCommandQueue(&q, IID_PPV_ARGS(&m_commandQueue)), "CreateCommandQueue");
    for (uint32_t i = 0; i < FrameCount; ++i)
        throwIfFailed(m_device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&m_commandAllocators[i])), "CreateCommandAllocator");
    throwIfFailed(m_device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT, m_commandAllocators[0].Get(), nullptr, IID_PPV_ARGS(&m_commandList)), "CreateCommandList");
    throwIfFailed(m_commandList->Close(), "Close initial command list");
    throwIfFailed(m_device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&m_fence)), "CreateFence");
    m_fenceEvent.reset(CreateEvent(nullptr, FALSE, FALSE, nullptr));
    if (!m_fenceEvent) throw std::runtime_error("CreateEvent failed.");
}

void DxrRenderer::createSwapChain(HWND hwnd)
{
    m_swapChain = sample_utilities::dxr::createSwapChain(m_factory.Get(), m_commandQueue.Get(), hwnd, FrameCount, m_config.width, m_config.height);
    m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
}

void DxrRenderer::createDescriptorHeaps()
{
    D3D12_DESCRIPTOR_HEAP_DESC rtv = {};
    rtv.Type = D3D12_DESCRIPTOR_HEAP_TYPE_RTV;
    rtv.NumDescriptors = FrameCount + 2u;
    throwIfFailed(
        m_device->CreateDescriptorHeap(&rtv, IID_PPV_ARGS(&m_rtvHeap)),
        "CreateDescriptorHeap(RTV)");
    m_rtvDescriptorSize =
        m_device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV);

    D3D12_DESCRIPTOR_HEAP_DESC dsv = {};
    dsv.Type = D3D12_DESCRIPTOR_HEAP_TYPE_DSV;
    dsv.NumDescriptors = 1;
    throwIfFailed(
        m_device->CreateDescriptorHeap(&dsv, IID_PPV_ARGS(&m_dsvHeap)),
        "CreateDescriptorHeap(DSV)");
    m_dsvDescriptorSize =
        m_device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_DSV);

    // u0 is the off-screen color UAV and t1 is the visible-ground
    // world-position/mask SRV used by ShadowRayGen.
    D3D12_DESCRIPTOR_HEAP_DESC shaderVisible = {};
    shaderVisible.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
    shaderVisible.NumDescriptors = 2u;
    shaderVisible.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
    throwIfFailed(
        m_device->CreateDescriptorHeap(
            &shaderVisible,
            IID_PPV_ARGS(&m_uavHeap)),
        "CreateDescriptorHeap(shadow SRV/UAV)");
    m_uavDescriptorSize = m_device->GetDescriptorHandleIncrementSize(
        D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV);

    D3D12_DESCRIPTOR_HEAP_DESC normalMaps = {};
    normalMaps.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
    normalMaps.NumDescriptors = MaxNormalTextureDescriptors;
    normalMaps.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
    throwIfFailed(
        m_device->CreateDescriptorHeap(
            &normalMaps,
            IID_PPV_ARGS(&m_normalMapSrvHeap)),
        "CreateDescriptorHeap(normal-map SRVs)");
    m_normalMapSrvDescriptorSize = m_device->GetDescriptorHandleIncrementSize(
        D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV);
}

void DxrRenderer::createNormalMapResources()
{
    const auto& sourceTextures = m_scene.skinningAsset.normalTextures();
    if (sourceTextures.size() + 1u > MaxNormalTextureDescriptors)
    {
        throw std::runtime_error(
            "The GLB references more normal textures than the benchmark descriptor table supports.");
    }
    if (!m_normalMapSrvHeap || m_normalMapSrvDescriptorSize == 0u)
        throw std::runtime_error("Normal-map SRV heap was not created.");

    const HRESULT comResult = CoInitializeEx(nullptr, COINIT_MULTITHREADED);
    const bool uninitializeCom = SUCCEEDED(comResult);
    if (FAILED(comResult) && comResult != RPC_E_CHANGED_MODE)
        throwIfFailed(comResult, "CoInitializeEx for WIC normal-map decode");

    std::vector<std::vector<DecodedNormalMip>> imageMipChains;
    try
    {
        DecodedNormalMip flat;
        flat.width = 1u;
        flat.height = 1u;
        flat.rgba = { 128u, 128u, 255u, 255u };
        imageMipChains.push_back(buildNormalAwareMipChain(std::move(flat)));
        for (std::size_t textureIndex = 0u;
             textureIndex < sourceTextures.size();
             ++textureIndex)
        {
            const GltfSkinning::NormalTexture& texture =
                sourceTextures[textureIndex];
            std::ostringstream status;
            status << "Decoding normal map " << (textureIndex + 1u)
                   << "/" << sourceTextures.size();
            const float fraction = sourceTextures.empty()
                ? 1.0f
                : static_cast<float>(textureIndex) /
                    static_cast<float>(sourceTextures.size());
            reportStartupProgress(0.18f + 0.04f * fraction, status.str());
            imageMipChains.push_back(buildNormalAwareMipChain(
                decodeNormalPngWithWic(texture.resolvedImagePath)));
        }
    }
    catch (...)
    {
        if (uninitializeCom)
            CoUninitialize();
        throw;
    }
    if (uninitializeCom)
        CoUninitialize();

    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset allocator for normal-map upload");
    throwIfFailed(
        m_commandList->Reset(m_commandAllocators[m_frameIndex].Get(), nullptr),
        "Reset command list for normal-map upload");

    m_normalMapTextures.clear();
    m_normalMapTextures.reserve(imageMipChains.size());
    std::vector<GpuBuffer> uploadBuffers;
    uploadBuffers.reserve(imageMipChains.size());

    for (std::size_t textureIndex = 0u;
         textureIndex < imageMipChains.size();
         ++textureIndex)
    {
        {
            std::ostringstream status;
            status << "Uploading normal texture " << (textureIndex + 1u)
                   << "/" << imageMipChains.size();
            const float fraction = static_cast<float>(textureIndex) /
                static_cast<float>(imageMipChains.size());
            reportStartupProgress(0.22f + 0.04f * fraction, status.str());
        }
        const std::vector<DecodedNormalMip>& mips = imageMipChains[textureIndex];
        if (mips.empty() || mips.size() > std::numeric_limits<UINT16>::max())
            throw std::runtime_error("Normal-map mip chain is empty or too large.");

        D3D12_RESOURCE_DESC textureDesc = {};
        textureDesc.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
        textureDesc.Width = mips.front().width;
        textureDesc.Height = mips.front().height;
        textureDesc.DepthOrArraySize = 1u;
        textureDesc.MipLevels = static_cast<UINT16>(mips.size());
        textureDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
        textureDesc.SampleDesc.Count = 1u;
        textureDesc.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN;

        NormalMapGpuTexture gpuTexture;
        gpuTexture.mipCount = static_cast<uint32_t>(mips.size());
        gpuTexture.canonicalPath = textureIndex == 0u
            ? std::string("<flat-normal-fallback>")
            : sourceTextures[textureIndex - 1u].resolvedImagePath;
        const D3D12_HEAP_PROPERTIES defaultHeap = heapProps(D3D12_HEAP_TYPE_DEFAULT);
        throwIfFailed(
            m_device->CreateCommittedResource(
                &defaultHeap,
                D3D12_HEAP_FLAG_NONE,
                &textureDesc,
                D3D12_RESOURCE_STATE_COPY_DEST,
                nullptr,
                IID_PPV_ARGS(&gpuTexture.resource)),
            "Create linear normal-map texture");

        const UINT subresourceCount = static_cast<UINT>(mips.size());
        std::vector<D3D12_PLACED_SUBRESOURCE_FOOTPRINT> footprints(subresourceCount);
        std::vector<UINT> rowCounts(subresourceCount);
        std::vector<UINT64> rowSizes(subresourceCount);
        UINT64 uploadSize = 0u;
        m_device->GetCopyableFootprints(
            &textureDesc,
            0u,
            subresourceCount,
            0u,
            footprints.data(),
            rowCounts.data(),
            rowSizes.data(),
            &uploadSize);
        GpuBuffer upload = createBuffer(
            uploadSize,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
        void* mapped = nullptr;
        throwIfFailed(upload.resource->Map(0u, nullptr, &mapped), "Map normal-map upload buffer");
        uint8_t* destination = static_cast<uint8_t*>(mapped);
        for (UINT mipIndex = 0u; mipIndex < subresourceCount; ++mipIndex)
        {
            const DecodedNormalMip& mip = mips[mipIndex];
            const UINT64 sourceRowBytes = static_cast<UINT64>(mip.width) * 4ull;
            if (rowSizes[mipIndex] < sourceRowBytes || rowCounts[mipIndex] != mip.height)
            {
                upload.resource->Unmap(0u, nullptr);
                throw std::runtime_error("Unexpected D3D12 normal-map upload footprint.");
            }
            for (UINT row = 0u; row < rowCounts[mipIndex]; ++row)
            {
                std::memcpy(
                    destination + footprints[mipIndex].Offset +
                        static_cast<std::size_t>(row) * footprints[mipIndex].Footprint.RowPitch,
                    mip.rgba.data() + static_cast<std::size_t>(row) * sourceRowBytes,
                    static_cast<std::size_t>(sourceRowBytes));
            }
        }
        upload.resource->Unmap(0u, nullptr);

        for (UINT mipIndex = 0u; mipIndex < subresourceCount; ++mipIndex)
        {
            D3D12_TEXTURE_COPY_LOCATION destinationLocation = {};
            destinationLocation.pResource = gpuTexture.resource.Get();
            destinationLocation.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
            destinationLocation.SubresourceIndex = mipIndex;
            D3D12_TEXTURE_COPY_LOCATION sourceLocation = {};
            sourceLocation.pResource = upload.resource.Get();
            sourceLocation.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
            sourceLocation.PlacedFootprint = footprints[mipIndex];
            m_commandList->CopyTextureRegion(
                &destinationLocation,
                0u,
                0u,
                0u,
                &sourceLocation,
                nullptr);
        }
        D3D12_RESOURCE_BARRIER barrier = transitionBarrier(
            gpuTexture.resource.Get(),
            D3D12_RESOURCE_STATE_COPY_DEST,
            D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        m_commandList->ResourceBarrier(1u, &barrier);
        uploadBuffers.push_back(std::move(upload));
        m_normalMapTextures.push_back(std::move(gpuTexture));
    }

    reportStartupProgress(0.26f, "Finishing normal-map uploads and descriptors");
    executeInitializationCommandsAndWait("Close normal-map upload command list");

    D3D12_CPU_DESCRIPTOR_HANDLE descriptor =
        m_normalMapSrvHeap->GetCPUDescriptorHandleForHeapStart();
    auto createSrv = [&](ID3D12Resource* resource, uint32_t mipCount)
    {
        D3D12_SHADER_RESOURCE_VIEW_DESC srv = {};
        srv.Format = DXGI_FORMAT_R8G8B8A8_UNORM; // Linear UNORM, never _SRGB.
        srv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        srv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        srv.Texture2D.MostDetailedMip = 0u;
        srv.Texture2D.MipLevels = mipCount;
        srv.Texture2D.ResourceMinLODClamp = 0.0f;
        m_device->CreateShaderResourceView(resource, &srv, descriptor);
        descriptor.ptr += m_normalMapSrvDescriptorSize;
    };
    for (const NormalMapGpuTexture& texture : m_normalMapTextures)
        createSrv(texture.resource.Get(), texture.mipCount);
    for (uint32_t index = static_cast<uint32_t>(m_normalMapTextures.size());
         index < MaxNormalTextureDescriptors;
         ++index)
    {
        createSrv(
            m_normalMapTextures.front().resource.Get(),
            m_normalMapTextures.front().mipCount);
    }

    std::cout
        << "Normal-map resources: authored images=" << sourceTextures.size()
        << ", descriptors=" << MaxNormalTextureDescriptors
        << ", format=R8G8B8A8_UNORM linear, normal-aware NPOT-safe mips=yes"
        << ", sampler=linear/trilinear/repeat\n";
}

void DxrRenderer::createBackBufferRtvs()
{
    D3D12_CPU_DESCRIPTOR_HANDLE handle = m_rtvHeap->GetCPUDescriptorHandleForHeapStart();
    for (uint32_t i = 0; i < FrameCount; ++i)
    {
        throwIfFailed(m_swapChain->GetBuffer(i, IID_PPV_ARGS(&m_renderTargets[i])), "SwapChain GetBuffer");
        m_device->CreateRenderTargetView(m_renderTargets[i].Get(), nullptr, handle);
        handle.ptr += m_rtvDescriptorSize;
    }
}

void DxrRenderer::createOffscreenTargets()
{
    if (m_config.width == 0u || m_config.height == 0u)
        throw std::runtime_error("Cannot create zero-sized off-screen targets.");

    const D3D12_HEAP_PROPERTIES hp = heapProps(D3D12_HEAP_TYPE_DEFAULT);

    D3D12_RESOURCE_DESC colorDesc = {};
    colorDesc.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
    colorDesc.Width = m_config.width;
    colorDesc.Height = m_config.height;
    colorDesc.DepthOrArraySize = 1;
    colorDesc.MipLevels = 1;
    colorDesc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    colorDesc.SampleDesc.Count = 1;
    colorDesc.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN;
    colorDesc.Flags = D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET |
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS;

    D3D12_CLEAR_VALUE colorClear = {};
    colorClear.Format = colorDesc.Format;
    colorClear.Color[0] = 0.035f;
    colorClear.Color[1] = 0.050f;
    colorClear.Color[2] = 0.075f;
    colorClear.Color[3] = 1.0f;

    throwIfFailed(
        m_device->CreateCommittedResource(
            &hp,
            D3D12_HEAP_FLAG_NONE,
            &colorDesc,
            D3D12_RESOURCE_STATE_RENDER_TARGET,
            &colorClear,
            IID_PPV_ARGS(&m_outputTexture)),
        "Create off-screen raster/shadow color texture");
    m_outputTextureState = D3D12_RESOURCE_STATE_RENDER_TARGET;

    D3D12_CPU_DESCRIPTOR_HANDLE offscreenRtv =
        m_rtvHeap->GetCPUDescriptorHandleForHeapStart();
    offscreenRtv.ptr += static_cast<SIZE_T>(OffscreenColorRtvIndex) *
        m_rtvDescriptorSize;
    m_device->CreateRenderTargetView(m_outputTexture.Get(), nullptr, offscreenRtv);

    D3D12_CPU_DESCRIPTOR_HANDLE colorUavHandle =
        m_uavHeap->GetCPUDescriptorHandleForHeapStart();
    colorUavHandle.ptr += static_cast<SIZE_T>(OffscreenColorUavIndex) *
        m_uavDescriptorSize;
    D3D12_UNORDERED_ACCESS_VIEW_DESC colorUav = {};
    colorUav.Format = colorDesc.Format;
    colorUav.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D;
    m_device->CreateUnorderedAccessView(
        m_outputTexture.Get(),
        nullptr,
        &colorUav,
        colorUavHandle);

    D3D12_RESOURCE_DESC receiverDesc = colorDesc;
    receiverDesc.Format = DXGI_FORMAT_R32G32B32A32_FLOAT;
    receiverDesc.Flags = D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET;

    D3D12_CLEAR_VALUE receiverClear = {};
    receiverClear.Format = receiverDesc.Format;
    receiverClear.Color[0] = 0.0f;
    receiverClear.Color[1] = 0.0f;
    receiverClear.Color[2] = 0.0f;
    receiverClear.Color[3] = 0.0f;

    throwIfFailed(
        m_device->CreateCommittedResource(
            &hp,
            D3D12_HEAP_FLAG_NONE,
            &receiverDesc,
            D3D12_RESOURCE_STATE_RENDER_TARGET,
            &receiverClear,
            IID_PPV_ARGS(&m_receiverTexture)),
        "Create ground receiver world-position/mask texture");
    m_receiverTextureState = D3D12_RESOURCE_STATE_RENDER_TARGET;

    D3D12_CPU_DESCRIPTOR_HANDLE receiverRtv =
        m_rtvHeap->GetCPUDescriptorHandleForHeapStart();
    receiverRtv.ptr += static_cast<SIZE_T>(ReceiverRtvIndex) *
        m_rtvDescriptorSize;
    m_device->CreateRenderTargetView(
        m_receiverTexture.Get(),
        nullptr,
        receiverRtv);

    D3D12_CPU_DESCRIPTOR_HANDLE receiverSrvHandle =
        m_uavHeap->GetCPUDescriptorHandleForHeapStart();
    receiverSrvHandle.ptr += static_cast<SIZE_T>(ReceiverSrvIndex) *
        m_uavDescriptorSize;
    D3D12_SHADER_RESOURCE_VIEW_DESC receiverSrv = {};
    receiverSrv.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
    receiverSrv.Format = receiverDesc.Format;
    receiverSrv.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
    receiverSrv.Texture2D.MipLevels = 1u;
    m_device->CreateShaderResourceView(
        m_receiverTexture.Get(),
        &receiverSrv,
        receiverSrvHandle);
}

void DxrRenderer::createDepthTexture()
{
    D3D12_RESOURCE_DESC depth = {};
    depth.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
    depth.Width = m_config.width;
    depth.Height = m_config.height;
    depth.DepthOrArraySize = 1;
    depth.MipLevels = 1;
    depth.Format = DXGI_FORMAT_D32_FLOAT;
    depth.SampleDesc.Count = 1;
    depth.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN;
    depth.Flags = D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL;

    D3D12_CLEAR_VALUE clearValue = {};
    clearValue.Format = DXGI_FORMAT_D32_FLOAT;
    clearValue.DepthStencil.Depth = 1.0f;
    clearValue.DepthStencil.Stencil = 0;

    const D3D12_HEAP_PROPERTIES hp = heapProps(D3D12_HEAP_TYPE_DEFAULT);
    throwIfFailed(
        m_device->CreateCommittedResource(
            &hp,
            D3D12_HEAP_FLAG_NONE,
            &depth,
            D3D12_RESOURCE_STATE_DEPTH_WRITE,
            &clearValue,
            IID_PPV_ARGS(&m_depthTexture)),
        "Create raster depth texture");

    D3D12_DEPTH_STENCIL_VIEW_DESC dsv = {};
    dsv.Format = DXGI_FORMAT_D32_FLOAT;
    dsv.ViewDimension = D3D12_DSV_DIMENSION_TEXTURE2D;
    dsv.Flags = D3D12_DSV_FLAG_NONE;
    m_device->CreateDepthStencilView(
        m_depthTexture.Get(),
        &dsv,
        m_dsvHeap->GetCPUDescriptorHandleForHeapStart());
}

void DxrRenderer::resize(uint32_t width, uint32_t height)
{
    if (width == 0 || height == 0) return;
    if (width == m_config.width && height == m_config.height) return;
    waitForGpu();
    for (auto& r : m_renderTargets) r.Reset();
    m_depthTexture.Reset();
    m_outputTexture.Reset();
    m_receiverTexture.Reset();
    m_config.width = width;
    m_config.height = height;
    throwIfFailed(
        m_swapChain->ResizeBuffers(
            FrameCount,
            width,
            height,
            DXGI_FORMAT_R8G8B8A8_UNORM,
            0),
        "ResizeBuffers");
    m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
    createBackBufferRtvs();
    createOffscreenTargets();
    createDepthTexture();
}

DxrRenderer::GpuBuffer DxrRenderer::createBuffer(uint64_t size, D3D12_HEAP_TYPE heapType, D3D12_RESOURCE_STATES initialState, D3D12_RESOURCE_FLAGS flags)
{
    return sample_utilities::dxr::createBuffer<GpuBuffer>(m_device.Get(), size, heapType, initialState, flags);
}

DxrRenderer::GpuBuffer DxrRenderer::createUploadStagingBufferWithData(
    const void* data,
    uint64_t size)
{
    GpuBuffer b = createBuffer(size, D3D12_HEAP_TYPE_UPLOAD, D3D12_RESOURCE_STATE_GENERIC_READ);
    if (size == 0u)
    {
        const uint8_t zero = 0u;
        writeUploadBuffer(b, &zero, sizeof(zero), "Map dummy upload staging buffer");
    }
    else
    {
        writeUploadBuffer(b, data, size, "Map upload staging buffer");
    }
    return b;
}

void DxrRenderer::writeUploadBuffer(
    GpuBuffer& uploadBuffer,
    const void* data,
    uint64_t size,
    const char* context)
{
    if (!uploadBuffer.resource || uploadBuffer.heapType != D3D12_HEAP_TYPE_UPLOAD)
        throw std::runtime_error(std::string(context) + ": destination is not an UPLOAD-heap buffer.");
    if (size > uploadBuffer.size)
        throw std::runtime_error(std::string(context) + ": upload write exceeds the staging buffer.");
    if (size != 0u && data == nullptr)
        throw std::runtime_error(std::string(context) + ": non-empty upload has null source data.");

    void* destination = nullptr;
    const D3D12_RANGE readRange = { 0u, 0u };
    throwIfFailed(uploadBuffer.resource->Map(0, &readRange, &destination), context);
    if (size != 0u)
        std::memcpy(destination, data, static_cast<std::size_t>(size));
    const D3D12_RANGE writtenRange = { 0u, static_cast<SIZE_T>(size) };
    uploadBuffer.resource->Unmap(0, &writtenRange);
}

DxrRenderer::GpuBuffer DxrRenderer::createDefaultBufferWithDataRecorded(
    const void* data,
    uint64_t size,
    D3D12_RESOURCE_STATES finalState,
    std::vector<GpuBuffer>& uploadStagingBuffers,
    D3D12_RESOURCE_FLAGS flags)
{
    GpuBuffer destination = createBuffer(
        size,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST,
        flags);
    uploadStagingBuffers.push_back(createUploadStagingBufferWithData(data, size));
    const GpuBuffer& staging = uploadStagingBuffers.back();
    m_commandList->CopyBufferRegion(
        destination.resource.Get(),
        0,
        staging.resource.Get(),
        0,
        destination.size);
    if (finalState != D3D12_RESOURCE_STATE_COPY_DEST)
    {
        D3D12_RESOURCE_BARRIER barrier = transitionBarrier(
            destination.resource.Get(),
            D3D12_RESOURCE_STATE_COPY_DEST,
            finalState);
        m_commandList->ResourceBarrier(1, &barrier);
    }
    return destination;
}

void DxrRenderer::executeInitializationCommandsAndWait(const char* closeContext)
{
    throwIfFailed(m_commandList->Close(), closeContext);
    ID3D12CommandList* lists[] = { m_commandList.Get() };
    m_commandQueue->ExecuteCommandLists(1, lists);
    waitForGpu();
}

DxrRenderer::GpuBuffer DxrRenderer::createDefaultBufferWithDataImmediate(
    const void* data,
    uint64_t size,
    D3D12_RESOURCE_STATES finalState,
    D3D12_RESOURCE_FLAGS flags)
{
    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset allocator for immediate DEFAULT-heap upload");
    throwIfFailed(
        m_commandList->Reset(m_commandAllocators[m_frameIndex].Get(), nullptr),
        "Reset command list for immediate DEFAULT-heap upload");

    std::vector<GpuBuffer> uploadStagingBuffers;
    uploadStagingBuffers.reserve(1u);
    GpuBuffer destination = createDefaultBufferWithDataRecorded(
        data,
        size,
        finalState,
        uploadStagingBuffers,
        flags);
    executeInitializationCommandsAndWait("Close immediate DEFAULT-heap upload command list");
    return destination;
}

void DxrRenderer::recordUploadToDefault(
    GpuBuffer& destination,
    D3D12_RESOURCE_STATES& destinationState,
    const GpuBuffer& uploadBuffer,
    uint64_t size,
    D3D12_RESOURCE_STATES finalState)
{
    if (!destination.resource || destination.heapType != D3D12_HEAP_TYPE_DEFAULT)
        throw std::runtime_error("Per-frame upload destination is not a DEFAULT-heap buffer.");
    if (!uploadBuffer.resource || uploadBuffer.heapType != D3D12_HEAP_TYPE_UPLOAD)
        throw std::runtime_error("Per-frame upload source is not an UPLOAD-heap staging buffer.");
    if (size > destination.size || size > uploadBuffer.size)
        throw std::runtime_error("Per-frame upload size exceeds its source or destination buffer.");

    if (destinationState != D3D12_RESOURCE_STATE_COPY_DEST)
    {
        D3D12_RESOURCE_BARRIER toCopy = transitionBarrier(
            destination.resource.Get(),
            destinationState,
            D3D12_RESOURCE_STATE_COPY_DEST);
        m_commandList->ResourceBarrier(1, &toCopy);
    }
    m_commandList->CopyBufferRegion(
        destination.resource.Get(),
        0,
        uploadBuffer.resource.Get(),
        0,
        size);
    if (finalState != D3D12_RESOURCE_STATE_COPY_DEST)
    {
        D3D12_RESOURCE_BARRIER toFinal = transitionBarrier(
            destination.resource.Get(),
            D3D12_RESOURCE_STATE_COPY_DEST,
            finalState);
        m_commandList->ResourceBarrier(1, &toFinal);
    }
    destinationState = finalState;
}

DxrRenderer::GpuInverseTranspose3x3 DxrRenderer::makeGpuInverseTransposeMatrix(
    const Affine3x4& transform,
    bool usable)
{
    auto identity = []()
    {
        GpuInverseTranspose3x3 result = {};
        result.column0 = DirectX::XMFLOAT4(1.0f, 0.0f, 0.0f, 0.0f);
        result.column1 = DirectX::XMFLOAT4(0.0f, 1.0f, 0.0f, 0.0f);
        result.column2 = DirectX::XMFLOAT4(0.0f, 0.0f, 1.0f, 0.0f);
        return result;
    };

    if (!usable)
        return identity();

    const Vec3 linearColumn0 = {
        transform.m[0][0], transform.m[1][0], transform.m[2][0] };
    const Vec3 linearColumn1 = {
        transform.m[0][1], transform.m[1][1], transform.m[2][1] };
    const Vec3 linearColumn2 = {
        transform.m[0][2], transform.m[1][2], transform.m[2][2] };
    const Vec3 cofactorColumn0 = SampleMath::cross(linearColumn1, linearColumn2);
    const Vec3 cofactorColumn1 = SampleMath::cross(linearColumn2, linearColumn0);
    const Vec3 cofactorColumn2 = SampleMath::cross(linearColumn0, linearColumn1);
    const float determinant = SampleMath::dot(linearColumn0, cofactorColumn0);
    if (!std::isfinite(determinant) || std::fabs(determinant) <= 1.0e-30f)
        return identity();

    const float inverseDeterminant = 1.0f / determinant;
    const Vec3 inverseTransposeColumn0 = cofactorColumn0 * inverseDeterminant;
    const Vec3 inverseTransposeColumn1 = cofactorColumn1 * inverseDeterminant;
    const Vec3 inverseTransposeColumn2 = cofactorColumn2 * inverseDeterminant;
    if (!isFiniteVec3(inverseTransposeColumn0) ||
        !isFiniteVec3(inverseTransposeColumn1) ||
        !isFiniteVec3(inverseTransposeColumn2))
    {
        return identity();
    }

    GpuInverseTranspose3x3 result = {};
    result.column0 = DirectX::XMFLOAT4(
        inverseTransposeColumn0.x,
        inverseTransposeColumn0.y,
        inverseTransposeColumn0.z,
        0.0f);
    result.column1 = DirectX::XMFLOAT4(
        inverseTransposeColumn1.x,
        inverseTransposeColumn1.y,
        inverseTransposeColumn1.z,
        0.0f);
    result.column2 = DirectX::XMFLOAT4(
        inverseTransposeColumn2.x,
        inverseTransposeColumn2.y,
        inverseTransposeColumn2.z,
        0.0f);
    return result;
}

void DxrRenderer::validateGpuLocalResourcePolicy() const
{
    uint64_t defaultHeapBytes = 0;
    uint64_t uploadStagingBytes = 0;
    uint64_t readbackBytes = 0;
    std::size_t defaultHeapBufferCount = 0u;
    std::size_t uploadStagingBufferCount = 0u;
    std::size_t readbackBufferCount = 0u;

    auto actualHeapType = [&](const char* name, const GpuBuffer& buffer)
    {
        D3D12_HEAP_PROPERTIES properties = {};
        D3D12_HEAP_FLAGS flags = D3D12_HEAP_FLAG_NONE;
        throwIfFailed(
            buffer.resource->GetHeapProperties(&properties, &flags),
            name);
        return properties.Type;
    };

    auto requireDefault = [&](const char* name, const GpuBuffer& buffer)
    {
        if (!buffer.resource)
            return;
        const D3D12_HEAP_TYPE reportedType = actualHeapType(name, buffer);
        if (buffer.heapType != D3D12_HEAP_TYPE_DEFAULT ||
            reportedType != D3D12_HEAP_TYPE_DEFAULT)
        {
            throw std::runtime_error(
                std::string("GPU-local resource policy violation: ") + name +
                " is renderer-visible but is not in a DEFAULT heap.");
        }
        defaultHeapBytes += buffer.size;
        ++defaultHeapBufferCount;
    };

    auto requireUploadStaging = [&](const char* name, const GpuBuffer& buffer)
    {
        if (!buffer.resource)
            return;
        const D3D12_HEAP_TYPE reportedType = actualHeapType(name, buffer);
        if (buffer.heapType != D3D12_HEAP_TYPE_UPLOAD ||
            reportedType != D3D12_HEAP_TYPE_UPLOAD)
        {
            throw std::runtime_error(
                std::string("Upload-staging policy violation: ") + name +
                " is expected to be CPU-visible UPLOAD memory.");
        }
        uploadStagingBytes += buffer.size;
        ++uploadStagingBufferCount;
    };

    auto requireReadback = [&](const char* name, const GpuBuffer& buffer)
    {
        if (!buffer.resource)
            return;
        const D3D12_HEAP_TYPE reportedType = actualHeapType(name, buffer);
        if (buffer.heapType != D3D12_HEAP_TYPE_READBACK ||
            reportedType != D3D12_HEAP_TYPE_READBACK)
        {
            throw std::runtime_error(
                std::string("Readback policy violation: ") + name +
                " is expected to be CPU-visible READBACK memory.");
        }
        readbackBytes += buffer.size;
        ++readbackBufferCount;
    };

    auto requireDefaultTexture = [&](const char* name, ID3D12Resource* resource)
    {
        if (!resource)
            return;
        D3D12_HEAP_PROPERTIES properties = {};
        D3D12_HEAP_FLAGS flags = D3D12_HEAP_FLAG_NONE;
        throwIfFailed(
            resource->GetHeapProperties(&properties, &flags),
            name);
        if (properties.Type != D3D12_HEAP_TYPE_DEFAULT)
        {
            throw std::runtime_error(
                std::string("GPU-local texture policy violation: ") + name +
                " is not in a DEFAULT heap.");
        }
    };

    requireDefault("shader table", m_shaderTable);
    requireDefault("raster camera constants", m_cameraBuffer);
    requireDefault("GPU timing HUD instance buffer", m_gpuTimingHudInstanceBuffer);
    requireDefault("tet raster vertex buffer", m_tetRasterVertexBuffer);
    if (hasSkinnedNormalSource()) requireDefault("tet source normal bindings", m_tetSourceNormalBindings);
    requireDefault("tet raster index buffer", m_tetRasterIndexBuffer);
    requireDefault("tet normal-map triangle metadata", m_tetNormalTriangles);
    requireDefault("full raster color vertex buffer", m_fullRasterVertexBuffer);
    requireDefault("full source index buffer", m_fullMeshIndexBuffer);
    requireDefault("full normal-map triangle metadata", m_fullNormalTriangles);
    requireDefault("full rest positions", m_fullRestPositions);
    requireDefault("full rest normals", m_fullRestNormals);
    requireDefault("full rest tangents", m_fullRestTangents);
    requireDefault("full influence ranges", m_fullInfluenceRanges);
    requireDefault("full influences", m_fullInfluences);
    requireDefault("full skinned positions", m_fullSkinnedPositions);
    requireDefault("full skinned normals", m_fullSkinnedNormals);
    requireDefault("full skinned tangents", m_fullSkinnedTangents);
    requireDefault("shared full-BLAS scratch", m_fullMeshBlasScratch);
    requireDefault("full TLAS instance descriptors", m_fullMeshInstanceDescs);
    requireDefault("full TLAS result", m_fullTlasResult);
    requireDefault("full TLAS scratch", m_fullTlasScratch);
    requireDefault("ground vertex buffer", m_groundVertexBuffer);
    requireDefault("ground index buffer", m_groundIndexBuffer);
    requireDefault("static mini-mesh vertex arena", m_staticMiniMeshVertexArena);
    requireDefault("static mini-mesh index arena", m_staticMiniMeshIndexArena);
    requireDefault("TLAS result", m_tlasResult);
    requireDefault("TLAS scratch", m_tlasScratch);
    requireDefault("CPU-authored instance descriptors", m_cpuInstanceDescs);
    requireDefault("CPU-authored inverse-transpose matrices", m_cpuInverseTransposeMatrices);

    requireDefault("animation constants", m_gpuAnimationConstants);
    requireDefault("current bone matrices", m_gpuBoneMatrices);
    requireDefault("previous bone matrices", m_gpuPrevBoneMatrices);
    requireDefault("rest cage vertices", m_gpuRestVertices);
    requireDefault("cage influence ranges", m_gpuInfluenceRanges);
    requireDefault("cage influences", m_gpuInfluences);
    requireDefault("tet metadata", m_gpuTets);
    requireDefault("compact instance metadata", m_gpuInstanceInfos);
    requireDefault("current skinned cage", m_gpuSkinnedVertices);
    requireDefault("previous skinned cage", m_gpuPrevSkinnedVertices);
    requireDefault("GPU instance descriptors", m_gpuInstanceDescs);
    requireDefault("GPU inverse-transpose matrices", m_gpuInverseTransposeMatrices);

    requireDefault("tet reconstruction errors", m_gpuTetReconstructionErrors);
    requireDefault("tet quality candidates", m_gpuTetQualityCandidates);
    requireDefault("tet render modes", m_gpuTetRenderModes);

    for (const Blas& blas : m_blases)
        requireDefault("static mini-mesh BLAS", blas.result);

    for (const FullMeshBlas& fullBlas : m_fullMeshBlases)
        requireDefault("full updateable BLAS", fullBlas.result);

    for (const GpuBuffer& buffer : m_cameraUpload)
        requireUploadStaging("camera upload staging", buffer);
    for (const GpuBuffer& buffer : m_gpuTimingHudInstanceUpload)
        requireUploadStaging("GPU timing HUD instance staging", buffer);
    for (const GpuBuffer& buffer : m_cpuInstanceDescUpload)
        requireUploadStaging("CPU instance-descriptor staging", buffer);
    for (const GpuBuffer& buffer : m_cpuInverseTransposeUpload)
        requireUploadStaging("CPU inverse-transpose staging", buffer);
    for (const GpuBuffer& buffer : m_gpuAnimationConstantsUpload)
        requireUploadStaging("animation-constant staging", buffer);
    for (const GpuBuffer& buffer : m_gpuBoneMatricesUpload)
        requireUploadStaging("current-bone staging", buffer);
    for (const GpuBuffer& buffer : m_gpuPrevBoneMatricesUpload)
        requireUploadStaging("previous-bone staging", buffer);
    for (const GpuBuffer& buffer : m_cpuSkinnedVerticesUpload)
        requireUploadStaging("current CPU-cage staging", buffer);
    for (const GpuBuffer& buffer : m_cpuPrevSkinnedVerticesUpload)
        requireUploadStaging("previous CPU-cage staging", buffer);

    requireReadback("GPU timestamp readback", m_gpuTimestampReadback);

    requireDefaultTexture("raster depth texture", m_depthTexture.Get());
    requireDefaultTexture("off-screen raster/shadow color", m_outputTexture.Get());
    requireDefaultTexture("ground/object receiver position/diffuse", m_receiverTexture.Get());
    for (const NormalMapGpuTexture& texture : m_normalMapTextures)
    {
        requireDefaultTexture(
            texture.canonicalPath.c_str(),
            texture.resource.Get());
    }

    std::cout
        << "GPU-local resource audit: DEFAULT buffers="
        << defaultHeapBufferCount
        << " (" << defaultHeapBytes << " bytes), persistent UPLOAD staging="
        << uploadStagingBufferCount
        << " (" << uploadStagingBytes
        << " bytes), READBACK buffers=" << readbackBufferCount
        << " (" << readbackBytes
        << " bytes). No renderer-visible buffer remains in an UPLOAD heap; "
        << "READBACK memory is used only for unbound GPU timing results.\n";
}

void DxrRenderer::createCameraBuffer()
{
    const uint64_t byteCount = alignTo(
        sizeof(RasterConstants),
        D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT);
    m_cameraBuffer = createBuffer(
        byteCount,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_cameraBufferState = D3D12_RESOURCE_STATE_COPY_DEST;
    for (GpuBuffer& staging : m_cameraUpload)
    {
        staging = createBuffer(
            byteCount,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
    }
}

void DxrRenderer::createGpuTimingResources()
{
    D3D12_QUERY_HEAP_DESC queryDesc = {};
    queryDesc.Type = D3D12_QUERY_HEAP_TYPE_TIMESTAMP;
    queryDesc.Count = FrameCount * GpuTimestampPointCount;
    queryDesc.NodeMask = 0;
    throwIfFailed(
        m_device->CreateQueryHeap(
            &queryDesc,
            IID_PPV_ARGS(&m_gpuTimestampQueryHeap)),
        "CreateQueryHeap(GPU timestamps)");

    const uint64_t readbackBytes =
        static_cast<uint64_t>(queryDesc.Count) * sizeof(uint64_t);
    m_gpuTimestampReadback = createBuffer(
        readbackBytes,
        D3D12_HEAP_TYPE_READBACK,
        D3D12_RESOURCE_STATE_COPY_DEST);

    throwIfFailed(
        m_commandQueue->GetTimestampFrequency(&m_gpuTimestampFrequency),
        "GetTimestampFrequency");
    if (m_gpuTimestampFrequency == 0u)
        throw std::runtime_error("The direct command queue reported a zero timestamp frequency.");

    resetGpuTimingHistory();
}

void DxrRenderer::createGpuTimingHudResources()
{
    const uint64_t byteCount =
        static_cast<uint64_t>(MaxGpuTimingHudInstances) *
        sizeof(GpuTimingHudInstance);
    m_gpuTimingHudInstanceBuffer = createBuffer(
        byteCount,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuTimingHudInstanceState = D3D12_RESOURCE_STATE_COPY_DEST;
    for (GpuBuffer& staging : m_gpuTimingHudInstanceUpload)
    {
        staging = createBuffer(
            byteCount,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
    }
    m_cpuGpuTimingHudInstances.reserve(MaxGpuTimingHudInstances);
}

std::wstring DxrRenderer::findShaderPath() const
{
    const std::wstring configured = widen(m_config.shaderFile);
    if (fileExists(configured)) return configured;
    const std::wstring fromExe = executableDirectory() + L"\\" + configured;
    if (fileExists(fromExe)) return fromExe;
    throw std::runtime_error("Cannot find HLSL shader file: " + m_config.shaderFile);
}

std::wstring DxrRenderer::findRasterShaderPath() const
{
    const std::wstring configured = widen(m_config.rasterShaderFile);
    if (fileExists(configured)) return configured;
    const std::wstring fromExe = executableDirectory() + L"\\" + configured;
    if (fileExists(fromExe)) return fromExe;
    throw std::runtime_error("Cannot find HLSL raster shader file: " + m_config.rasterShaderFile);
}

std::wstring DxrRenderer::findTetUpdateShaderPath() const
{
    const std::wstring configured = widen(m_config.tetUpdateShaderFile);
    if (fileExists(configured)) return configured;
    const std::wstring fromExe = executableDirectory() + L"\\" + configured;
    if (fileExists(fromExe)) return fromExe;
    throw std::runtime_error("Cannot find HLSL compute shader file: " + m_config.tetUpdateShaderFile);
}

std::wstring DxrRenderer::findGpuTimingHudShaderPath() const
{
    const std::wstring configured = widen(m_config.gpuTimingHudShaderFile);
    if (fileExists(configured)) return configured;
    const std::wstring fromExe = executableDirectory() + L"\\" + configured;
    if (fileExists(fromExe)) return fromExe;
    throw std::runtime_error(
        "Cannot find HLSL GPU timing HUD shader file: " +
        m_config.gpuTimingHudShaderFile);
}

std::wstring DxrRenderer::findFullMeshShaderPath() const
{
    const std::wstring configured = widen(m_config.fullMeshShaderFile);
    if (fileExists(configured)) return configured;
    const std::wstring fromExe = executableDirectory() + L"\\" + configured;
    if (fileExists(fromExe)) return fromExe;
    throw std::runtime_error(
        "Cannot find HLSL full-mesh shader file: " +
        m_config.fullMeshShaderFile);
}

ID3D12Resource* DxrRenderer::activeShadowTlasResource() const
{
    return fullMeshModeActive()
        ? m_fullTlasResult.resource.Get()
        : m_tlasResult.resource.Get();
}

void DxrRenderer::createRaytracingPipeline()
{
    ComPtr<IDxcBlob> dxil = compileDxrLibrary(findShaderPath());

    D3D12_DESCRIPTOR_RANGE colorUavRange = {};
    colorUavRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_UAV;
    colorUavRange.NumDescriptors = 1u;
    colorUavRange.BaseShaderRegister = 0u;
    colorUavRange.RegisterSpace = 0u;
    colorUavRange.OffsetInDescriptorsFromTableStart = 0u;

    D3D12_DESCRIPTOR_RANGE receiverSrvRange = {};
    receiverSrvRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
    receiverSrvRange.NumDescriptors = 1u;
    receiverSrvRange.BaseShaderRegister = 1u;
    receiverSrvRange.RegisterSpace = 0u;
    receiverSrvRange.OffsetInDescriptorsFromTableStart = 0u;

    D3D12_ROOT_PARAMETER params[4] = {};
    params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV; // t0: tet TLAS
    params[0].Descriptor.ShaderRegister = 0u;
    params[0].Descriptor.RegisterSpace = 0u;
    params[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    params[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE; // u0: color
    params[1].DescriptorTable.NumDescriptorRanges = 1u;
    params[1].DescriptorTable.pDescriptorRanges = &colorUavRange;
    params[1].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    params[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE; // t1: receiver
    params[2].DescriptorTable.NumDescriptorRanges = 1u;
    params[2].DescriptorTable.pDescriptorRanges = &receiverSrvRange;
    params[2].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    params[3].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV; // b0: camera/light/shadow
    params[3].Descriptor.ShaderRegister = 0u;
    params[3].Descriptor.RegisterSpace = 0u;
    params[3].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    D3D12_ROOT_SIGNATURE_DESC rootDesc = {};
    rootDesc.NumParameters = _countof(params);
    rootDesc.pParameters = params;
    rootDesc.Flags = D3D12_ROOT_SIGNATURE_FLAG_NONE;

    ComPtr<ID3DBlob> signature;
    ComPtr<ID3DBlob> errors;
    const HRESULT serializeResult = D3D12SerializeRootSignature(
        &rootDesc,
        D3D_ROOT_SIGNATURE_VERSION_1,
        &signature,
        &errors);
    if (FAILED(serializeResult))
    {
        if (errors)
            OutputDebugStringA(static_cast<const char*>(errors->GetBufferPointer()));
        throwIfFailed(serializeResult, "D3D12SerializeRootSignature(shadow DXR)");
    }
    throwIfFailed(
        m_device->CreateRootSignature(
            0,
            signature->GetBufferPointer(),
            signature->GetBufferSize(),
            IID_PPV_ARGS(&m_globalRootSignature)),
        "CreateRootSignature(shadow DXR)");

    const wchar_t* raygen = L"ShadowRayGen";
    const wchar_t* miss = L"ShadowMiss";
    const wchar_t* closestHit = L"ShadowClosestHit";
    const wchar_t* hitGroup = L"ShadowHitGroup";

    D3D12_EXPORT_DESC exports[3] = {};
    exports[0].Name = raygen;
    exports[1].Name = miss;
    exports[2].Name = closestHit;

    D3D12_DXIL_LIBRARY_DESC library = {};
    library.DXILLibrary.pShaderBytecode = dxil->GetBufferPointer();
    library.DXILLibrary.BytecodeLength = dxil->GetBufferSize();
    library.NumExports = _countof(exports);
    library.pExports = exports;

    D3D12_HIT_GROUP_DESC hitGroupDesc = {};
    hitGroupDesc.HitGroupExport = hitGroup;
    hitGroupDesc.Type = D3D12_HIT_GROUP_TYPE_TRIANGLES;
    hitGroupDesc.ClosestHitShaderImport = closestHit;

    D3D12_RAYTRACING_SHADER_CONFIG shaderConfig = {};
    shaderConfig.MaxPayloadSizeInBytes = sizeof(uint32_t);
    shaderConfig.MaxAttributeSizeInBytes = 2u * sizeof(float);

    D3D12_GLOBAL_ROOT_SIGNATURE globalRoot = {};
    globalRoot.pGlobalRootSignature = m_globalRootSignature.Get();

    D3D12_RAYTRACING_PIPELINE_CONFIG pipelineConfig = {};
    pipelineConfig.MaxTraceRecursionDepth = 1u;

    D3D12_STATE_SUBOBJECT subobjects[5] = {};
    subobjects[0].Type = D3D12_STATE_SUBOBJECT_TYPE_DXIL_LIBRARY;
    subobjects[0].pDesc = &library;
    subobjects[1].Type = D3D12_STATE_SUBOBJECT_TYPE_HIT_GROUP;
    subobjects[1].pDesc = &hitGroupDesc;
    subobjects[2].Type = D3D12_STATE_SUBOBJECT_TYPE_RAYTRACING_SHADER_CONFIG;
    subobjects[2].pDesc = &shaderConfig;
    subobjects[3].Type = D3D12_STATE_SUBOBJECT_TYPE_GLOBAL_ROOT_SIGNATURE;
    subobjects[3].pDesc = &globalRoot;
    subobjects[4].Type = D3D12_STATE_SUBOBJECT_TYPE_RAYTRACING_PIPELINE_CONFIG;
    subobjects[4].pDesc = &pipelineConfig;

    D3D12_STATE_OBJECT_DESC stateDesc = {};
    stateDesc.Type = D3D12_STATE_OBJECT_TYPE_RAYTRACING_PIPELINE;
    stateDesc.NumSubobjects = _countof(subobjects);
    stateDesc.pSubobjects = subobjects;
    throwIfFailed(
        m_device->CreateStateObject(
            &stateDesc,
            IID_PPV_ARGS(&m_rtStateObject)),
        "CreateStateObject(shadow DXR pipeline)");
    throwIfFailed(
        m_rtStateObject.As(&m_rtStateProperties),
        "Query shadow ID3D12StateObjectProperties");
}

void DxrRenderer::createTetRasterPipeline()
{
    const std::wstring shaderPath = findRasterShaderPath();
    ComPtr<IDxcBlob> tetVertexShader =
        compileGraphicsShader(shaderPath, L"TetRasterVS", L"vs_6_0");
    ComPtr<IDxcBlob> tetPixelShader =
        compileGraphicsShader(shaderPath, L"TetRasterPS", L"ps_6_0");
    ComPtr<IDxcBlob> groundVertexShader =
        compileGraphicsShader(shaderPath, L"GroundVS", L"vs_6_0");
    ComPtr<IDxcBlob> groundPixelShader =
        compileGraphicsShader(shaderPath, L"GroundPS", L"ps_6_0");

    D3D12_DESCRIPTOR_RANGE normalTextureRange = {};
    normalTextureRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
    normalTextureRange.NumDescriptors = MaxNormalTextureDescriptors;
    normalTextureRange.BaseShaderRegister = 0u;
    normalTextureRange.RegisterSpace = 1u;
    normalTextureRange.OffsetInDescriptorsFromTableStart = 0u;

    D3D12_ROOT_PARAMETER params[8] = {};
    params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
    params[0].Descriptor.ShaderRegister = 0u;
    params[0].Descriptor.RegisterSpace = 0u;
    params[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;

    params[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
    params[1].Descriptor.ShaderRegister = 0u;
    params[1].Descriptor.RegisterSpace = 0u;
    params[1].ShaderVisibility = D3D12_SHADER_VISIBILITY_VERTEX;

    params[2].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
    params[2].Descriptor.ShaderRegister = 1u;
    params[2].Descriptor.RegisterSpace = 0u;
    params[2].ShaderVisibility = D3D12_SHADER_VISIBILITY_VERTEX;

    params[3].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
    params[3].Descriptor.ShaderRegister = 2u;
    params[3].Descriptor.RegisterSpace = 0u;
    params[3].ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;

    params[4].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
    params[4].DescriptorTable.NumDescriptorRanges = 1u;
    params[4].DescriptorTable.pDescriptorRanges = &normalTextureRange;
    params[4].ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;

    if (hasSkinnedNormalSource())
    {
        for (uint32_t i = 0; i < 3u; ++i)
        {
            params[5u + i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
            params[5u + i].Descriptor.ShaderRegister = 3u + i;
            params[5u + i].ShaderVisibility = D3D12_SHADER_VISIBILITY_VERTEX;
        }
    }

    D3D12_STATIC_SAMPLER_DESC normalSampler = {};
    normalSampler.Filter = D3D12_FILTER_MIN_MAG_MIP_LINEAR;
    normalSampler.AddressU = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
    normalSampler.AddressV = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
    normalSampler.AddressW = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
    normalSampler.MipLODBias = 0.0f;
    normalSampler.MaxAnisotropy = 1u;
    normalSampler.ComparisonFunc = D3D12_COMPARISON_FUNC_ALWAYS;
    normalSampler.BorderColor = D3D12_STATIC_BORDER_COLOR_OPAQUE_BLACK;
    normalSampler.MinLOD = 0.0f;
    normalSampler.MaxLOD = D3D12_FLOAT32_MAX;
    normalSampler.ShaderRegister = 0u;
    normalSampler.RegisterSpace = 1u;
    normalSampler.ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;

    D3D12_ROOT_SIGNATURE_DESC rootDesc = {};
    rootDesc.NumParameters = hasSkinnedNormalSource() ? 8u : 5u;
    rootDesc.pParameters = params;
    rootDesc.NumStaticSamplers = 1u;
    rootDesc.pStaticSamplers = &normalSampler;
    rootDesc.Flags = D3D12_ROOT_SIGNATURE_FLAG_ALLOW_INPUT_ASSEMBLER_INPUT_LAYOUT;

    ComPtr<ID3DBlob> signature;
    ComPtr<ID3DBlob> errors;
    const HRESULT serializeResult = D3D12SerializeRootSignature(
        &rootDesc,
        D3D_ROOT_SIGNATURE_VERSION_1,
        &signature,
        &errors);
    if (FAILED(serializeResult))
    {
        if (errors)
            OutputDebugStringA(static_cast<const char*>(errors->GetBufferPointer()));
        throwIfFailed(serializeResult, "D3D12SerializeRootSignature(tet raster)");
    }
    throwIfFailed(
        m_device->CreateRootSignature(
            0,
            signature->GetBufferPointer(),
            signature->GetBufferSize(),
            IID_PPV_ARGS(&m_tetRasterRootSignature)),
        "CreateRootSignature(tet raster)");

    const D3D12_INPUT_ELEMENT_DESC inputElements[] = {
        { "POSITION", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0,
          static_cast<UINT>(offsetof(TetRasterVertex, restLocalPosition)),
          D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0 },
        { "NORMAL", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0,
          static_cast<UINT>(offsetof(TetRasterVertex, restNormal)),
          D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0 },
        { "TANGENT", 0, DXGI_FORMAT_R32G32B32_FLOAT, 0,
          static_cast<UINT>(offsetof(TetRasterVertex, restTangent)),
          D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0 },
        { "TEXCOORD", 0, DXGI_FORMAT_R32G32_FLOAT, 0,
          static_cast<UINT>(offsetof(TetRasterVertex, texcoord)),
          D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0 },
        { "COLOR", 0, DXGI_FORMAT_R8G8B8A8_UNORM, 0,
          static_cast<UINT>(offsetof(TetRasterVertex, colorRgba8)),
          D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0 },
        { "INSTANCEINDEX", 0, DXGI_FORMAT_R32_UINT, 0,
          static_cast<UINT>(offsetof(TetRasterVertex, instanceIndex)),
          D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0 }
    };

    D3D12_GRAPHICS_PIPELINE_STATE_DESC basePso = {};
    basePso.pRootSignature = m_tetRasterRootSignature.Get();
    basePso.InputLayout.pInputElementDescs = inputElements;
    basePso.InputLayout.NumElements = _countof(inputElements);
    basePso.BlendState.AlphaToCoverageEnable = FALSE;
    basePso.BlendState.IndependentBlendEnable = FALSE;
    for (D3D12_RENDER_TARGET_BLEND_DESC& target : basePso.BlendState.RenderTarget)
    {
        target.BlendEnable = FALSE;
        target.LogicOpEnable = FALSE;
        target.SrcBlend = D3D12_BLEND_ONE;
        target.DestBlend = D3D12_BLEND_ZERO;
        target.BlendOp = D3D12_BLEND_OP_ADD;
        target.SrcBlendAlpha = D3D12_BLEND_ONE;
        target.DestBlendAlpha = D3D12_BLEND_ZERO;
        target.BlendOpAlpha = D3D12_BLEND_OP_ADD;
        target.LogicOp = D3D12_LOGIC_OP_NOOP;
        target.RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL;
    }
    basePso.SampleMask = UINT_MAX;
    basePso.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
    basePso.RasterizerState.CullMode = D3D12_CULL_MODE_NONE;
    basePso.RasterizerState.FrontCounterClockwise = FALSE;
    basePso.RasterizerState.DepthBias = D3D12_DEFAULT_DEPTH_BIAS;
    basePso.RasterizerState.DepthBiasClamp = D3D12_DEFAULT_DEPTH_BIAS_CLAMP;
    basePso.RasterizerState.SlopeScaledDepthBias =
        D3D12_DEFAULT_SLOPE_SCALED_DEPTH_BIAS;
    basePso.RasterizerState.DepthClipEnable = TRUE;
    basePso.RasterizerState.MultisampleEnable = FALSE;
    basePso.RasterizerState.AntialiasedLineEnable = FALSE;
    basePso.RasterizerState.ForcedSampleCount = 0;
    basePso.RasterizerState.ConservativeRaster =
        D3D12_CONSERVATIVE_RASTERIZATION_MODE_OFF;
    basePso.DepthStencilState.DepthEnable = TRUE;
    basePso.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ALL;
    basePso.DepthStencilState.DepthFunc = D3D12_COMPARISON_FUNC_LESS;
    basePso.DepthStencilState.StencilEnable = FALSE;
    basePso.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
    basePso.NumRenderTargets = 2u;
    basePso.RTVFormats[0] = DXGI_FORMAT_R8G8B8A8_UNORM;
    basePso.RTVFormats[1] = DXGI_FORMAT_R32G32B32A32_FLOAT;
    basePso.DSVFormat = DXGI_FORMAT_D32_FLOAT;
    basePso.SampleDesc.Count = 1u;

    D3D12_GRAPHICS_PIPELINE_STATE_DESC tetPso = basePso;
    tetPso.VS.pShaderBytecode = tetVertexShader->GetBufferPointer();
    tetPso.VS.BytecodeLength = tetVertexShader->GetBufferSize();
    tetPso.PS.pShaderBytecode = tetPixelShader->GetBufferPointer();
    tetPso.PS.BytecodeLength = tetPixelShader->GetBufferSize();
    throwIfFailed(
        m_device->CreateGraphicsPipelineState(
            &tetPso,
            IID_PPV_ARGS(&m_tetRasterPso)),
        "CreateGraphicsPipelineState(tet raster MRT)");

    if (hasSkinnedNormalSource())
    {
        const auto skinnedVs = compileGraphicsShader(shaderPath, L"TetRasterVS", L"vs_6_0", true);
        tetPso.VS = {skinnedVs->GetBufferPointer(), skinnedVs->GetBufferSize()};
        throwIfFailed(m_device->CreateGraphicsPipelineState(
            &tetPso, IID_PPV_ARGS(&m_tetRasterSkinnedNormalsPso)),
            "CreateGraphicsPipelineState(source-skinned tet normals)");
    }

    D3D12_GRAPHICS_PIPELINE_STATE_DESC groundPso = basePso;
    groundPso.VS.pShaderBytecode = groundVertexShader->GetBufferPointer();
    groundPso.VS.BytecodeLength = groundVertexShader->GetBufferSize();
    groundPso.PS.pShaderBytecode = groundPixelShader->GetBufferPointer();
    groundPso.PS.BytecodeLength = groundPixelShader->GetBufferSize();
    throwIfFailed(
        m_device->CreateGraphicsPipelineState(
            &groundPso,
            IID_PPV_ARGS(&m_groundRasterPso)),
        "CreateGraphicsPipelineState(ground raster MRT)");
}

void DxrRenderer::createFullMeshPipeline()
{
    const std::wstring shaderPath = findFullMeshShaderPath();
    ComPtr<IDxcBlob> skinShader =
        compileComputeShader(shaderPath, L"FullMeshSkinCS");
    ComPtr<IDxcBlob> vertexShader =
        compileGraphicsShader(shaderPath, L"FullMeshVS", L"vs_6_0");
    ComPtr<IDxcBlob> pixelShader =
        compileGraphicsShader(shaderPath, L"FullMeshPS", L"ps_6_0");

    D3D12_ROOT_PARAMETER computeParams[10] = {};
    computeParams[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
    computeParams[0].Constants.ShaderRegister = 0u;
    computeParams[0].Constants.RegisterSpace = 0u;
    computeParams[0].Constants.Num32BitValues = 4u;
    computeParams[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    for (uint32_t i = 0u; i < 6u; ++i)
    {
        computeParams[1u + i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
        computeParams[1u + i].Descriptor.ShaderRegister = i;
        computeParams[1u + i].Descriptor.RegisterSpace = 0u;
        computeParams[1u + i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }
    for (uint32_t i = 0u; i < 3u; ++i)
    {
        computeParams[7u + i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
        computeParams[7u + i].Descriptor.ShaderRegister = i;
        computeParams[7u + i].Descriptor.RegisterSpace = 0u;
        computeParams[7u + i].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }

    D3D12_ROOT_SIGNATURE_DESC computeRootDesc = {};
    computeRootDesc.NumParameters = _countof(computeParams);
    computeRootDesc.pParameters = computeParams;
    computeRootDesc.Flags = D3D12_ROOT_SIGNATURE_FLAG_NONE;

    ComPtr<ID3DBlob> signature;
    ComPtr<ID3DBlob> errors;
    HRESULT result = D3D12SerializeRootSignature(
        &computeRootDesc,
        D3D_ROOT_SIGNATURE_VERSION_1,
        &signature,
        &errors);
    if (FAILED(result))
    {
        if (errors)
            OutputDebugStringA(static_cast<const char*>(errors->GetBufferPointer()));
        throwIfFailed(result, "D3D12SerializeRootSignature(full mesh skin)");
    }
    throwIfFailed(
        m_device->CreateRootSignature(
            0u,
            signature->GetBufferPointer(),
            signature->GetBufferSize(),
            IID_PPV_ARGS(&m_fullMeshSkinRootSignature)),
        "CreateRootSignature(full mesh skin)");

    D3D12_COMPUTE_PIPELINE_STATE_DESC computePso = {};
    computePso.pRootSignature = m_fullMeshSkinRootSignature.Get();
    computePso.CS.pShaderBytecode = skinShader->GetBufferPointer();
    computePso.CS.BytecodeLength = skinShader->GetBufferSize();
    throwIfFailed(
        m_device->CreateComputePipelineState(
            &computePso,
            IID_PPV_ARGS(&m_fullMeshSkinPso)),
        "CreateComputePipelineState(FullMeshSkinCS)");
    if (hasSkinnedNormalSource())
    {
        const auto attributes = compileComputeShader(shaderPath, L"FullMeshNormalsCS");
        computePso.CS = { attributes->GetBufferPointer(), attributes->GetBufferSize() };
        throwIfFailed(m_device->CreateComputePipelineState(
            &computePso, IID_PPV_ARGS(&m_fullMeshNormalsSkinPso)),
            "CreateComputePipelineState(FullMeshNormalsCS)");
    }


    D3D12_DESCRIPTOR_RANGE normalTextureRange = {};
    normalTextureRange.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
    normalTextureRange.NumDescriptors = MaxNormalTextureDescriptors;
    normalTextureRange.BaseShaderRegister = 0u;
    normalTextureRange.RegisterSpace = 1u;
    normalTextureRange.OffsetInDescriptorsFromTableStart = 0u;

    D3D12_ROOT_PARAMETER rasterParams[6] = {};
    rasterParams[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
    rasterParams[0].Descriptor.ShaderRegister = 0u;
    rasterParams[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    for (uint32_t i = 0u; i < 3u; ++i)
    {
        rasterParams[1u + i].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
        rasterParams[1u + i].Descriptor.ShaderRegister = i;
        rasterParams[1u + i].ShaderVisibility = D3D12_SHADER_VISIBILITY_VERTEX;
    }
    rasterParams[4].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
    rasterParams[4].Descriptor.ShaderRegister = 3u;
    rasterParams[4].Descriptor.RegisterSpace = 0u;
    rasterParams[4].ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;
    rasterParams[5].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
    rasterParams[5].DescriptorTable.NumDescriptorRanges = 1u;
    rasterParams[5].DescriptorTable.pDescriptorRanges = &normalTextureRange;
    rasterParams[5].ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;

    D3D12_STATIC_SAMPLER_DESC normalSampler = {};
    normalSampler.Filter = D3D12_FILTER_MIN_MAG_MIP_LINEAR;
    normalSampler.AddressU = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
    normalSampler.AddressV = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
    normalSampler.AddressW = D3D12_TEXTURE_ADDRESS_MODE_WRAP;
    normalSampler.MaxAnisotropy = 1u;
    normalSampler.ComparisonFunc = D3D12_COMPARISON_FUNC_ALWAYS;
    normalSampler.BorderColor = D3D12_STATIC_BORDER_COLOR_OPAQUE_BLACK;
    normalSampler.MinLOD = 0.0f;
    normalSampler.MaxLOD = D3D12_FLOAT32_MAX;
    normalSampler.ShaderRegister = 0u;
    normalSampler.RegisterSpace = 1u;
    normalSampler.ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;

    D3D12_ROOT_SIGNATURE_DESC rasterRootDesc = {};
    rasterRootDesc.NumParameters = _countof(rasterParams);
    rasterRootDesc.pParameters = rasterParams;
    rasterRootDesc.NumStaticSamplers = 1u;
    rasterRootDesc.pStaticSamplers = &normalSampler;
    rasterRootDesc.Flags = D3D12_ROOT_SIGNATURE_FLAG_ALLOW_INPUT_ASSEMBLER_INPUT_LAYOUT;
    signature.Reset();
    errors.Reset();
    result = D3D12SerializeRootSignature(
        &rasterRootDesc,
        D3D_ROOT_SIGNATURE_VERSION_1,
        &signature,
        &errors);
    if (FAILED(result))
    {
        if (errors)
            OutputDebugStringA(static_cast<const char*>(errors->GetBufferPointer()));
        throwIfFailed(result, "D3D12SerializeRootSignature(full mesh raster)");
    }
    throwIfFailed(
        m_device->CreateRootSignature(
            0u,
            signature->GetBufferPointer(),
            signature->GetBufferSize(),
            IID_PPV_ARGS(&m_fullMeshRasterRootSignature)),
        "CreateRootSignature(full mesh raster)");

    const D3D12_INPUT_ELEMENT_DESC inputElements[] = {
        { "COLOR", 0u, DXGI_FORMAT_R8G8B8A8_UNORM, 0u,
          static_cast<UINT>(offsetof(FullRasterVertex, colorRgba8)),
          D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0u },
        { "TEXCOORD", 0u, DXGI_FORMAT_R32G32_FLOAT, 0u,
          static_cast<UINT>(offsetof(FullRasterVertex, texcoord)),
          D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0u },
        { "TEXCOORD", 1u, DXGI_FORMAT_R32_UINT, 0u,
          static_cast<UINT>(offsetof(FullRasterVertex, skinTangent)),
          D3D12_INPUT_CLASSIFICATION_PER_VERTEX_DATA, 0u }
    };
    D3D12_GRAPHICS_PIPELINE_STATE_DESC rasterPso = {};
    rasterPso.pRootSignature = m_fullMeshRasterRootSignature.Get();
    rasterPso.VS.pShaderBytecode = vertexShader->GetBufferPointer();
    rasterPso.VS.BytecodeLength = vertexShader->GetBufferSize();
    rasterPso.PS.pShaderBytecode = pixelShader->GetBufferPointer();
    rasterPso.PS.BytecodeLength = pixelShader->GetBufferSize();
    rasterPso.InputLayout.pInputElementDescs = inputElements;
    rasterPso.InputLayout.NumElements = _countof(inputElements);
    rasterPso.BlendState.AlphaToCoverageEnable = FALSE;
    rasterPso.BlendState.IndependentBlendEnable = FALSE;
    for (D3D12_RENDER_TARGET_BLEND_DESC& target : rasterPso.BlendState.RenderTarget)
    {
        target.BlendEnable = FALSE;
        target.LogicOpEnable = FALSE;
        target.SrcBlend = D3D12_BLEND_ONE;
        target.DestBlend = D3D12_BLEND_ZERO;
        target.BlendOp = D3D12_BLEND_OP_ADD;
        target.SrcBlendAlpha = D3D12_BLEND_ONE;
        target.DestBlendAlpha = D3D12_BLEND_ZERO;
        target.BlendOpAlpha = D3D12_BLEND_OP_ADD;
        target.LogicOp = D3D12_LOGIC_OP_NOOP;
        target.RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL;
    }
    rasterPso.SampleMask = UINT_MAX;
    rasterPso.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
    // Source foliage is partly double-sided. One common no-cull PSO keeps the
    // full and tet benchmark paths visually comparable without material draws.
    rasterPso.RasterizerState.CullMode = D3D12_CULL_MODE_NONE;
    rasterPso.RasterizerState.FrontCounterClockwise = FALSE;
    rasterPso.RasterizerState.DepthBias = D3D12_DEFAULT_DEPTH_BIAS;
    rasterPso.RasterizerState.DepthBiasClamp = D3D12_DEFAULT_DEPTH_BIAS_CLAMP;
    rasterPso.RasterizerState.SlopeScaledDepthBias =
        D3D12_DEFAULT_SLOPE_SCALED_DEPTH_BIAS;
    rasterPso.RasterizerState.DepthClipEnable = TRUE;
    rasterPso.RasterizerState.MultisampleEnable = FALSE;
    rasterPso.RasterizerState.AntialiasedLineEnable = FALSE;
    rasterPso.RasterizerState.ForcedSampleCount = 0u;
    rasterPso.RasterizerState.ConservativeRaster =
        D3D12_CONSERVATIVE_RASTERIZATION_MODE_OFF;
    rasterPso.DepthStencilState.DepthEnable = TRUE;
    rasterPso.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ALL;
    rasterPso.DepthStencilState.DepthFunc = D3D12_COMPARISON_FUNC_LESS;
    rasterPso.DepthStencilState.StencilEnable = FALSE;
    rasterPso.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
    rasterPso.NumRenderTargets = 2u;
    rasterPso.RTVFormats[0] = DXGI_FORMAT_R8G8B8A8_UNORM;
    rasterPso.RTVFormats[1] = DXGI_FORMAT_R32G32B32A32_FLOAT;
    rasterPso.DSVFormat = DXGI_FORMAT_D32_FLOAT;
    rasterPso.SampleDesc.Count = 1u;
    throwIfFailed(
        m_device->CreateGraphicsPipelineState(
            &rasterPso,
            IID_PPV_ARGS(&m_fullMeshRasterPso)),
        "CreateGraphicsPipelineState(full mesh raster MRT)");
}

void DxrRenderer::createGpuTimingHudPipeline()
{
    const std::wstring shaderPath = findGpuTimingHudShaderPath();
    ComPtr<IDxcBlob> vertexShader =
        compileGraphicsShader(shaderPath, L"GpuTimingHudVS", L"vs_6_0");
    ComPtr<IDxcBlob> pixelShader =
        compileGraphicsShader(shaderPath, L"GpuTimingHudPS", L"ps_6_0");

    D3D12_ROOT_PARAMETER params[2] = {};
    params[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
    params[0].Constants.ShaderRegister = 0;
    params[0].Constants.RegisterSpace = 0;
    params[0].Constants.Num32BitValues = 2;
    params[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_VERTEX;

    params[1].ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
    params[1].Descriptor.ShaderRegister = 0;
    params[1].Descriptor.RegisterSpace = 0;
    params[1].ShaderVisibility = D3D12_SHADER_VISIBILITY_VERTEX;

    D3D12_ROOT_SIGNATURE_DESC rootDesc = {};
    rootDesc.NumParameters = _countof(params);
    rootDesc.pParameters = params;
    rootDesc.Flags = D3D12_ROOT_SIGNATURE_FLAG_NONE;

    ComPtr<ID3DBlob> signature;
    ComPtr<ID3DBlob> errors;
    const HRESULT serializeResult = D3D12SerializeRootSignature(
        &rootDesc,
        D3D_ROOT_SIGNATURE_VERSION_1,
        &signature,
        &errors);
    if (FAILED(serializeResult))
    {
        if (errors)
            OutputDebugStringA(static_cast<const char*>(errors->GetBufferPointer()));
        throwIfFailed(serializeResult, "D3D12SerializeRootSignature(GPU timing HUD)");
    }
    throwIfFailed(
        m_device->CreateRootSignature(
            0,
            signature->GetBufferPointer(),
            signature->GetBufferSize(),
            IID_PPV_ARGS(&m_gpuTimingHudRootSignature)),
        "CreateRootSignature(GPU timing HUD)");

    D3D12_GRAPHICS_PIPELINE_STATE_DESC pso = {};
    pso.pRootSignature = m_gpuTimingHudRootSignature.Get();
    pso.VS.pShaderBytecode = vertexShader->GetBufferPointer();
    pso.VS.BytecodeLength = vertexShader->GetBufferSize();
    pso.PS.pShaderBytecode = pixelShader->GetBufferPointer();
    pso.PS.BytecodeLength = pixelShader->GetBufferSize();
    pso.InputLayout.pInputElementDescs = nullptr;
    pso.InputLayout.NumElements = 0;

    pso.BlendState.AlphaToCoverageEnable = FALSE;
    pso.BlendState.IndependentBlendEnable = FALSE;
    for (D3D12_RENDER_TARGET_BLEND_DESC& target : pso.BlendState.RenderTarget)
    {
        target.BlendEnable = TRUE;
        target.LogicOpEnable = FALSE;
        target.SrcBlend = D3D12_BLEND_SRC_ALPHA;
        target.DestBlend = D3D12_BLEND_INV_SRC_ALPHA;
        target.BlendOp = D3D12_BLEND_OP_ADD;
        target.SrcBlendAlpha = D3D12_BLEND_ONE;
        target.DestBlendAlpha = D3D12_BLEND_INV_SRC_ALPHA;
        target.BlendOpAlpha = D3D12_BLEND_OP_ADD;
        target.LogicOp = D3D12_LOGIC_OP_NOOP;
        target.RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL;
    }

    pso.SampleMask = UINT_MAX;
    pso.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
    pso.RasterizerState.CullMode = D3D12_CULL_MODE_NONE;
    pso.RasterizerState.FrontCounterClockwise = FALSE;
    pso.RasterizerState.DepthBias = D3D12_DEFAULT_DEPTH_BIAS;
    pso.RasterizerState.DepthBiasClamp = D3D12_DEFAULT_DEPTH_BIAS_CLAMP;
    pso.RasterizerState.SlopeScaledDepthBias =
        D3D12_DEFAULT_SLOPE_SCALED_DEPTH_BIAS;
    pso.RasterizerState.DepthClipEnable = TRUE;
    pso.RasterizerState.MultisampleEnable = FALSE;
    pso.RasterizerState.AntialiasedLineEnable = FALSE;
    pso.RasterizerState.ForcedSampleCount = 0;
    pso.RasterizerState.ConservativeRaster =
        D3D12_CONSERVATIVE_RASTERIZATION_MODE_OFF;

    pso.DepthStencilState.DepthEnable = FALSE;
    pso.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ZERO;
    pso.DepthStencilState.DepthFunc = D3D12_COMPARISON_FUNC_ALWAYS;
    pso.DepthStencilState.StencilEnable = FALSE;
    pso.DepthStencilState.StencilReadMask = D3D12_DEFAULT_STENCIL_READ_MASK;
    pso.DepthStencilState.StencilWriteMask = D3D12_DEFAULT_STENCIL_WRITE_MASK;
    pso.DepthStencilState.FrontFace.StencilFailOp = D3D12_STENCIL_OP_KEEP;
    pso.DepthStencilState.FrontFace.StencilDepthFailOp = D3D12_STENCIL_OP_KEEP;
    pso.DepthStencilState.FrontFace.StencilPassOp = D3D12_STENCIL_OP_KEEP;
    pso.DepthStencilState.FrontFace.StencilFunc = D3D12_COMPARISON_FUNC_ALWAYS;
    pso.DepthStencilState.BackFace = pso.DepthStencilState.FrontFace;

    pso.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
    pso.NumRenderTargets = 1;
    pso.RTVFormats[0] = DXGI_FORMAT_R8G8B8A8_UNORM;
    pso.DSVFormat = DXGI_FORMAT_D32_FLOAT;
    pso.SampleDesc.Count = 1;
    pso.SampleDesc.Quality = 0;

    throwIfFailed(
        m_device->CreateGraphicsPipelineState(
            &pso,
            IID_PPV_ARGS(&m_gpuTimingHudPso)),
        "CreateGraphicsPipelineState(GPU timing HUD)");
}

void DxrRenderer::createGpuCageUpdatePipeline()
{
    const std::wstring shaderPath = findTetUpdateShaderPath();
    ComPtr<IDxcBlob> skinDxil = compileComputeShader(shaderPath, L"SkinCageCS");
    ComPtr<IDxcBlob> instanceDxil = compileComputeShader(shaderPath, L"BuildInstanceDescsCS");

    D3D12_ROOT_PARAMETER params[CageRootCount] = {};
    params[CageRootConstants].ParameterType = D3D12_ROOT_PARAMETER_TYPE_CBV;
    params[CageRootConstants].Descriptor.ShaderRegister = 0u;
    params[CageRootConstants].ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    constexpr UINT srvRegisters[] = {0u, 1u, 2u, 3u, 4u, 5u, 6u, 13u, 14u};
    constexpr UINT uavRegisters[] = {0u, 1u, 2u, 7u, 3u};
    static_assert(CageRootCount == 1u + _countof(srvRegisters) + _countof(uavRegisters),
        "Cage root indices and reflected shader bindings must agree.");
    for (UINT i = 0u; i < _countof(srvRegisters); ++i)
    {
        auto& parameter = params[CageRootRestVertices + i];
        parameter.ParameterType = D3D12_ROOT_PARAMETER_TYPE_SRV;
        parameter.Descriptor.ShaderRegister = srvRegisters[i];
        parameter.ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }
    for (UINT i = 0u; i < _countof(uavRegisters); ++i)
    {
        auto& parameter = params[CageRootCurrentVertices + i];
        parameter.ParameterType = D3D12_ROOT_PARAMETER_TYPE_UAV;
        parameter.Descriptor.ShaderRegister = uavRegisters[i];
        parameter.ShaderVisibility = D3D12_SHADER_VISIBILITY_ALL;
    }

    D3D12_ROOT_SIGNATURE_DESC rs = {};
    rs.NumParameters = _countof(params);
    rs.pParameters = params;
    rs.Flags = D3D12_ROOT_SIGNATURE_FLAG_NONE;

    ComPtr<ID3DBlob> sig;
    ComPtr<ID3DBlob> err;
    HRESULT hr = D3D12SerializeRootSignature(&rs, D3D_ROOT_SIGNATURE_VERSION_1, &sig, &err);
    if (FAILED(hr))
    {
        if (err) OutputDebugStringA(static_cast<const char*>(err->GetBufferPointer()));
        throwIfFailed(hr, "D3D12SerializeRootSignature(tet update)");
    }
    throwIfFailed(m_device->CreateRootSignature(0, sig->GetBufferPointer(), sig->GetBufferSize(), IID_PPV_ARGS(&m_tetUpdateRootSignature)), "CreateRootSignature(tet update)");

    D3D12_COMPUTE_PIPELINE_STATE_DESC pso = {};
    pso.pRootSignature = m_tetUpdateRootSignature.Get();
    pso.CS.pShaderBytecode = skinDxil->GetBufferPointer();
    pso.CS.BytecodeLength = skinDxil->GetBufferSize();
    throwIfFailed(m_device->CreateComputePipelineState(&pso, IID_PPV_ARGS(&m_skinCagePso)), "CreateComputePipelineState(SkinCageCS)");

    pso.CS.pShaderBytecode = instanceDxil->GetBufferPointer();
    pso.CS.BytecodeLength = instanceDxil->GetBufferSize();
    throwIfFailed(m_device->CreateComputePipelineState(&pso, IID_PPV_ARGS(&m_buildInstancesPso)), "CreateComputePipelineState(BuildInstanceDescsCS)");
}

void DxrRenderer::createGpuCageUpdateResources()
{
    if (!m_scene.hasSkeletalPlayback())
        return;
    if (m_blases.empty())
    {
        throw std::runtime_error(
            "Cannot create GPU cage-update resources before BLASes exist.");
    }

    m_gpuBoneCount = static_cast<uint32_t>(std::max<std::size_t>(
        1u,
        m_scene.skinningAsset.boneCount()));

    std::vector<GpuInfluenceRange> ranges(m_scene.restVertices.size());
    std::vector<GpuInfluenceItem> items;
    for (std::size_t vertexIndex = 0;
         vertexIndex < m_scene.restVertices.size();
         ++vertexIndex)
    {
        ranges[vertexIndex].offset = static_cast<uint32_t>(items.size());
        const std::vector<GltfSkinning::Influence>& source =
            m_scene.cageVertexInfluences[vertexIndex];
        for (const GltfSkinning::Influence& influence : source)
        {
            if (influence.weight <= 0.0f || influence.boneID < 0 ||
                influence.boneID >= static_cast<int>(m_gpuBoneCount))
            {
                continue;
            }
            GpuInfluenceItem gpuInfluence;
            gpuInfluence.boneID = static_cast<uint32_t>(influence.boneID);
            gpuInfluence.weight = influence.weight;
            items.push_back(gpuInfluence);
        }
        if (items.size() == ranges[vertexIndex].offset)
        {
            GpuInfluenceItem fallback;
            fallback.boneID = 0;
            fallback.weight = 1.0f;
            items.push_back(fallback);
        }
        ranges[vertexIndex].count = static_cast<uint32_t>(
            items.size() - ranges[vertexIndex].offset);
    }

    std::vector<GpuInstanceInfo> instanceInfos(m_blases.size());
    for (std::size_t blasIndex = 0;
         blasIndex < m_blases.size();
         ++blasIndex)
    {
        const uint64_t staticAddress =
            m_blases[blasIndex].result.resource->GetGPUVirtualAddress();
        instanceInfos[blasIndex].tetIndex = m_blasTetIndices[blasIndex];
        instanceInfos[blasIndex].blasAddressLow =
            static_cast<uint32_t>(staticAddress & 0xffffffffull);
        instanceInfos[blasIndex].blasAddressHigh =
            static_cast<uint32_t>(staticAddress >> 32u);
        const uint64_t dynamicAddress = staticAddress;
        instanceInfos[blasIndex].dynamicBlasAddressLow =
            static_cast<uint32_t>(dynamicAddress & 0xffffffffull);
        instanceInfos[blasIndex].dynamicBlasAddressHigh =
            static_cast<uint32_t>(dynamicAddress >> 32u);
    }

    if (m_totalAnimatedCageVertexCount == 0u ||
        m_totalTetInstanceCount == 0u)
    {
        throw std::runtime_error(
            "Copy-major GPU animation counts were not initialized.");
    }

    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset allocator for GPU-local cage resources");
    throwIfFailed(
        m_commandList->Reset(
            m_commandAllocators[m_frameIndex].Get(),
            nullptr),
        "Reset command list for GPU-local cage resources");
    std::vector<GpuBuffer> uploadStagingBuffers;

    createTetDataBuffer(uploadStagingBuffers);

    const uint32_t totalBoneMatrixCount = checkedProductU32(
        m_copyCount,
        m_gpuBoneCount,
        "Copy-major bone matrix count");

    // Allocate the copy-major CPU output arrays once. The persistent worker
    // pool is capped at the reported hardware-thread count; logical copies are
    // scheduled in deterministic strided batches and still write disjoint ranges.
    m_cpuCurrentBoneMatrices.resize(totalBoneMatrixCount);
    m_cpuPreviousBoneMatrices.resize(totalBoneMatrixCount);
    try
    {
        m_poseSamplingWorkers =
            std::make_unique<PerInstanceWorkerPool>(m_copyCount);
    }
    catch (const std::exception& error)
    {
        throw std::runtime_error(
            std::string("Failed to create the hardware-capped pose-sampling worker pool: ") +
            error.what());
    }

    const uint64_t constantBytes = alignTo(
        sizeof(GpuAnimationConstants),
        D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT);
    const uint64_t boneBytes =
        sizeof(GpuBoneMatrix) * static_cast<uint64_t>(totalBoneMatrixCount);

    m_gpuAnimationConstants = createBuffer(
        constantBytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuAnimationConstantsState = D3D12_RESOURCE_STATE_COPY_DEST;
    m_gpuBoneMatrices = createBuffer(
        boneBytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuBoneMatricesState = D3D12_RESOURCE_STATE_COPY_DEST;
    m_gpuPrevBoneMatrices = createBuffer(
        boneBytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuPrevBoneMatricesState = D3D12_RESOURCE_STATE_COPY_DEST;

    for (uint32_t frame = 0; frame < FrameCount; ++frame)
    {
        m_gpuAnimationConstantsUpload[frame] = createBuffer(
            constantBytes,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
        m_gpuBoneMatricesUpload[frame] = createBuffer(
            boneBytes,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
        m_gpuPrevBoneMatricesUpload[frame] = createBuffer(
            boneBytes,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
    }

    m_gpuRestVertices = createDefaultBufferWithDataRecorded(
        m_scene.restVertices.data(),
        sizeof(Vec3) * m_scene.restVertices.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_gpuInfluenceRanges = createDefaultBufferWithDataRecorded(
        ranges.data(),
        sizeof(GpuInfluenceRange) * ranges.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_gpuInfluences = createDefaultBufferWithDataRecorded(
        items.data(),
        sizeof(GpuInfluenceItem) * items.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_gpuInstanceInfos = createDefaultBufferWithDataRecorded(
        instanceInfos.data(),
        sizeof(GpuInstanceInfo) * instanceInfos.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);

    m_gpuSkinnedVertices = createBuffer(
        sizeof(Vec3) * static_cast<uint64_t>(
            m_totalAnimatedCageVertexCount),
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_gpuPrevSkinnedVertices = createBuffer(
        sizeof(Vec3) * static_cast<uint64_t>(
            m_totalAnimatedCageVertexCount),
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_gpuSkinnedVertexState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    m_gpuPrevSkinnedVertexState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;

    m_gpuInstanceDescs = createBuffer(
        sizeof(D3D12_RAYTRACING_INSTANCE_DESC) *
            static_cast<uint64_t>(m_totalTetInstanceCount),
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_gpuInstanceDescState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    m_gpuInverseTransposeMatrices = createBuffer(
        sizeof(GpuInverseTranspose3x3) *
            static_cast<uint64_t>(m_totalTetInstanceCount),
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_gpuInverseTransposeState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;

    executeInitializationCommandsAndWait(
        "Close GPU-local cage-resource initialization command list");

    const uint32_t reportedHardwareThreads =
        m_poseSamplingWorkers->reportedHardwareThreads();
    std::cout
        << "CPU animation sampling: logical objects=" << m_copyCount
        << ", maximum task concurrency=" << m_poseSamplingWorkers->workerCount()
        << ", persistent background workers="
        << m_poseSamplingWorkers->backgroundWorkerCount()
        << ", effective reported-hardware-thread limit="
        << reportedHardwareThreads;
    if (m_copyCount > m_poseSamplingWorkers->workerCount())
        std::cout << " (multiple object jobs per worker; no oversubscription)";
    std::cout << "\n";
}

void DxrRenderer::createFullMeshResourcesAndBlases()
{
    if (!m_scene.hasSkeletalPlayback() ||
        !m_scene.skinningAsset.hasRenderableMesh())
    {
        return;
    }
    if (!m_fullMeshSkinPso || !m_fullMeshRasterPso ||
        !m_poseSamplingWorkers)
    {
        throw std::runtime_error(
            "Full-mesh pipeline or hardware-capped worker pool is unavailable.");
    }

    const auto& sourceVertices = m_scene.skinningAsset.renderVertices();
    const auto& sourceIndices = m_scene.skinningAsset.renderIndices();
    if (sourceVertices.empty() || sourceIndices.empty() ||
        sourceIndices.size() % 3u != 0u)
    {
        throw std::runtime_error(
            "The selected GLB/GLTF does not contain a valid indexed source mesh.");
    }
    if (sourceVertices.size() > std::numeric_limits<uint32_t>::max() ||
        sourceIndices.size() > std::numeric_limits<uint32_t>::max())
    {
        throw std::runtime_error("Full source mesh exceeds uint32 draw limits.");
    }

    m_fullMeshVertexCount = static_cast<uint32_t>(sourceVertices.size());
    m_fullMeshIndexCount = static_cast<uint32_t>(sourceIndices.size());
    const uint32_t totalVertexCount = checkedProductU32(
        m_copyCount,
        m_fullMeshVertexCount,
        "Copy-major full-mesh vertex count");

    std::vector<Vec3> restPositions(m_fullMeshVertexCount);
    std::vector<uint8_t> needsTangent(m_fullMeshVertexCount, 0u);
    for (const auto& primitive : m_scene.skinningAsset.renderPrimitives())
    {
        if (primitive.normalTextureIndex < 0) continue;
        const uint64_t end = static_cast<uint64_t>(primitive.firstIndex) + primitive.indexCount;
        if (end > sourceIndices.size()) throw std::runtime_error("Normal-map index range is invalid.");
        for (uint64_t i = primitive.firstIndex; i < end; ++i)
        {
            if (sourceIndices[i] >= needsTangent.size()) throw std::runtime_error("Normal-map vertex index is invalid.");
            needsTangent[sourceIndices[i]] = 1u;
        }
    }
    std::vector<Vec3> restNormals(m_fullMeshVertexCount);
    std::vector<Vec3> restTangents(m_fullMeshVertexCount);
    std::vector<FullRasterVertex> rasterVertices(m_fullMeshVertexCount);
    std::vector<GpuInfluenceRange> influenceRanges(m_fullMeshVertexCount);
    std::vector<GpuInfluenceItem> influenceItems;
    influenceItems.reserve(static_cast<std::size_t>(m_fullMeshVertexCount) * 4u);

    const uint32_t fullVertexProgressStride = std::max(
        1u,
        m_fullMeshVertexCount / 64u);
    for (uint32_t vertexIndex = 0u;
         vertexIndex < m_fullMeshVertexCount;
         ++vertexIndex)
    {
        if ((vertexIndex % fullVertexProgressStride) == 0u)
        {
            std::ostringstream status;
            status << "Preparing full-mesh vertices " << vertexIndex
                   << "/" << m_fullMeshVertexCount;
            const float fraction = static_cast<float>(vertexIndex) /
                static_cast<float>(m_fullMeshVertexCount);
            reportStartupProgress(0.91f + 0.015f * fraction, status.str());
        }
        const GltfSkinning::RenderVertex& source = sourceVertices[vertexIndex];
        if (!isFiniteVec3(source.position) || !isFiniteVec3(source.normal))
            throw std::runtime_error("Full source mesh contains a non-finite vertex.");
        restPositions[vertexIndex] = source.position;
        restNormals[vertexIndex] = SampleMath::normalize(source.normal);
        if (SampleMath::dot(restNormals[vertexIndex], restNormals[vertexIndex]) <= 1.0e-20f)
            restNormals[vertexIndex] = { 0.0f, 1.0f, 0.0f };
        rasterVertices[vertexIndex].skinTangent = needsTangent[vertexIndex];
        if (needsTangent[vertexIndex])
        {
            restTangents[vertexIndex] = source.tangent.xyz -
                restNormals[vertexIndex] * SampleMath::dot(
                    restNormals[vertexIndex], source.tangent.xyz);
            restTangents[vertexIndex] = SampleMath::normalize(restTangents[vertexIndex]);
            if (SampleMath::dot(restTangents[vertexIndex], restTangents[vertexIndex]) <= 1.0e-20f)
            {
                const Vec3 helper = std::fabs(restNormals[vertexIndex].y) < 0.9f
                    ? Vec3{ 0.0f, 1.0f, 0.0f }
                    : Vec3{ 1.0f, 0.0f, 0.0f };
                restTangents[vertexIndex] = SampleMath::normalize(
                    SampleMath::cross(helper, restNormals[vertexIndex]));
            }
        }
        rasterVertices[vertexIndex].colorRgba8 =
            packLinearColorRgba8(source.baseColor);
        rasterVertices[vertexIndex].texcoord = DirectX::XMFLOAT2(
            source.texcoord.u,
            source.texcoord.v);

        influenceRanges[vertexIndex] = appendSourceSkinInfluences(
            influenceItems, source.influences, needsTangent[vertexIndex] != 0u);
    }

    for (uint32_t index : sourceIndices)
    {
        if (index >= m_fullMeshVertexCount)
            throw std::runtime_error("Full source mesh index is out of range.");
    }

    std::vector<GpuNormalTriangle> normalTriangles(sourceIndices.size() / 3u);
    std::vector<uint8_t> assignedNormalTriangle(normalTriangles.size(), 0u);
    uint64_t normalMappedTriangleCount = 0u;
    uint64_t mixedTangentTriangleCount = 0u;
    const auto& renderPrimitives = m_scene.skinningAsset.renderPrimitives();
    for (std::size_t primitiveIndex = 0u;
         primitiveIndex < renderPrimitives.size();
         ++primitiveIndex)
    {
        const GltfSkinning::RenderPrimitive& primitive =
            renderPrimitives[primitiveIndex];
        std::ostringstream status;
        status << "Preparing full-mesh material ranges "
               << (primitiveIndex + 1u) << "/" << renderPrimitives.size();
        const float fraction = renderPrimitives.empty()
            ? 1.0f
            : static_cast<float>(primitiveIndex) /
                static_cast<float>(renderPrimitives.size());
        reportStartupProgress(0.925f + 0.01f * fraction, status.str());
        if ((primitive.firstIndex % 3u) != 0u ||
            (primitive.indexCount % 3u) != 0u ||
            static_cast<uint64_t>(primitive.firstIndex) + primitive.indexCount >
                sourceIndices.size())
        {
            throw std::runtime_error("Full-mesh render primitive has an invalid triangle range.");
        }
        const uint32_t firstTriangle = primitive.firstIndex / 3u;
        const uint32_t triangleCount = primitive.indexCount / 3u;
        for (uint32_t localTriangle = 0u;
             localTriangle < triangleCount;
             ++localTriangle)
        {
            const uint32_t triangleIndex = firstTriangle + localTriangle;
            GpuNormalTriangle& material = normalTriangles[triangleIndex];
            material.flags = primitive.doubleSided
                ? NormalTriangleDoubleSided
                : 0u;
            if (primitive.normalTextureIndex >= 0)
            {
                if (!primitive.hasNormalMapVertexAttributes)
                    throw std::runtime_error("A full-mesh normal material is missing UV/tangent inputs.");
                const uint32_t descriptorIndex = static_cast<uint32_t>(
                    primitive.normalTextureIndex + 1);
                if (descriptorIndex >= m_normalMapTextures.size())
                    throw std::runtime_error("Full-mesh normal-texture descriptor index is out of range.");
                material.textureDescriptorIndex = descriptorIndex;
                material.normalScale = primitive.normalTextureScale;
                material.flags |= NormalTriangleHasMap;

                const uint32_t indexBase = triangleIndex * 3u;
                const float signs[3] = {
                    sourceVertices[sourceIndices[indexBase + 0u]].tangent.w,
                    sourceVertices[sourceIndices[indexBase + 1u]].tangent.w,
                    sourceVertices[sourceIndices[indexBase + 2u]].tangent.w
                };
                const int sign0 = signs[0] < 0.0f ? -1 : 1;
                const int sign1 = signs[1] < 0.0f ? -1 : 1;
                const int sign2 = signs[2] < 0.0f ? -1 : 1;
                material.tangentHandedness =
                    sign0 == sign1 && sign0 == sign2
                        ? static_cast<float>(sign0)
                        : 0.0f;
                ++normalMappedTriangleCount;
                if (material.tangentHandedness == 0.0f)
                    ++mixedTangentTriangleCount;
            }
            assignedNormalTriangle[triangleIndex] = 1u;
        }
    }
    if (std::find(
            assignedNormalTriangle.begin(),
            assignedNormalTriangle.end(),
            static_cast<uint8_t>(0u)) != assignedNormalTriangle.end())
    {
        throw std::runtime_error("Full-mesh material ranges do not cover every raster triangle.");
    }

    // Seed the updateable BLASes with a valid copy-major pose. This startup-only
    // CPU skin uses the same sampled bone matrices and influence normalization as
    // FullMeshSkinCS; all steady-state animation remains GPU-side.
    reportStartupProgress(0.936f, "Sampling initial full-mesh animation poses");
    m_poseSamplingWorkers->run(
        m_copyCount,
        [this](uint32_t copyIndex)
        {
            sampleBoneMatricesForCopy(copyIndex, 0.0f, 0.0f);
        });

    std::vector<Vec3> initialPositions(totalVertexCount);
    std::vector<Vec3> initialNormals(totalVertexCount);
    std::vector<Vec3> initialTangents(totalVertexCount);
    reportStartupProgress(0.942f, "Skinning initial full-mesh BLAS vertices on the CPU");
    m_poseSamplingWorkers->run(
        m_copyCount,
        [&](uint32_t copyIndex)
        {
            const uint32_t boneBase = copyIndex * m_gpuBoneCount;
            const uint32_t vertexBase = copyIndex * m_fullMeshVertexCount;
            for (uint32_t vertexIndex = 0u;
                 vertexIndex < m_fullMeshVertexCount;
                 ++vertexIndex)
            {
                const Vec3 restPosition = restPositions[vertexIndex];
                const Vec3 restNormal = restNormals[vertexIndex];
                const Vec3 restTangent = restTangents[vertexIndex];
                const GpuInfluenceRange range = influenceRanges[vertexIndex];
                const bool skinTangent = (range.count & 0x80000000u) != 0u;
                const uint32_t influenceCount = range.count & 0x7fffffffu;
                Vec3 skinnedPosition = {};
                Vec3 skinnedNormal = {};
                Vec3 skinnedTangent = {};
                float usedWeight = 0.0f;
                for (uint32_t itemIndex = 0u;
                     itemIndex < influenceCount;
                     ++itemIndex)
                {
                    const GpuInfluenceItem& influence =
                        influenceItems[range.offset + itemIndex];
                    if (influence.boneID >= m_gpuBoneCount ||
                        influence.weight <= 0.0f)
                    {
                        continue;
                    }
                    const GpuBoneMatrix& bone =
                        m_cpuCurrentBoneMatrices[boneBase + influence.boneID];
                    const Vec3 transformedPosition = {
                        bone.c0.x * restPosition.x + bone.c1.x * restPosition.y +
                            bone.c2.x * restPosition.z + bone.c3.x,
                        bone.c0.y * restPosition.x + bone.c1.y * restPosition.y +
                            bone.c2.y * restPosition.z + bone.c3.y,
                        bone.c0.z * restPosition.x + bone.c1.z * restPosition.y +
                            bone.c2.z * restPosition.z + bone.c3.z
                    };
                    const Vec3 transformedNormal = {
                        bone.c0.x * restNormal.x + bone.c1.x * restNormal.y +
                            bone.c2.x * restNormal.z,
                        bone.c0.y * restNormal.x + bone.c1.y * restNormal.y +
                            bone.c2.y * restNormal.z,
                        bone.c0.z * restNormal.x + bone.c1.z * restNormal.y +
                            bone.c2.z * restNormal.z
                    };
                    const Vec3 transformedTangent = skinTangent ? Vec3{
                        bone.c0.x * restTangent.x + bone.c1.x * restTangent.y +
                            bone.c2.x * restTangent.z,
                        bone.c0.y * restTangent.x + bone.c1.y * restTangent.y +
                            bone.c2.y * restTangent.z,
                        bone.c0.z * restTangent.x + bone.c1.z * restTangent.y +
                            bone.c2.z * restTangent.z
                    } : Vec3{};
                    skinnedPosition = skinnedPosition +
                        transformedPosition * influence.weight;
                    skinnedNormal = skinnedNormal +
                        transformedNormal * influence.weight;
                    skinnedTangent = skinnedTangent +
                        transformedTangent * influence.weight;
                    usedWeight += influence.weight;
                }
                if (usedWeight > 1.0e-20f)
                {
                    skinnedPosition = skinnedPosition / usedWeight;
                    skinnedNormal = skinnedNormal / usedWeight;
                    skinnedTangent = skinnedTangent / usedWeight;
                }
                skinnedNormal = SampleMath::normalize(skinnedNormal);
                if (SampleMath::dot(skinnedNormal, skinnedNormal) <= 1.0e-20f)
                    skinnedNormal = { 0.0f, 1.0f, 0.0f };
                if (skinTangent)
                {
                    skinnedTangent = skinnedTangent - skinnedNormal *
                        SampleMath::dot(skinnedNormal, skinnedTangent);
                    skinnedTangent = SampleMath::normalize(skinnedTangent);
                    if (SampleMath::dot(skinnedTangent, skinnedTangent) <= 1.0e-20f)
                    {
                        const Vec3 helper = std::fabs(skinnedNormal.y) < 0.9f
                            ? Vec3{ 0.0f, 1.0f, 0.0f }
                            : Vec3{ 1.0f, 0.0f, 0.0f };
                        skinnedTangent = SampleMath::normalize(
                            SampleMath::cross(helper, skinnedNormal));
                    }
                }
                initialPositions[vertexBase + vertexIndex] = skinnedPosition;
                initialNormals[vertexBase + vertexIndex] = skinnedNormal;
                initialTangents[vertexBase + vertexIndex] = skinnedTangent;
            }
        });

    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset allocator for full-mesh initialization");
    throwIfFailed(
        m_commandList->Reset(m_commandAllocators[m_frameIndex].Get(), nullptr),
        "Reset command list for full-mesh initialization");
    std::vector<GpuBuffer> uploadStagingBuffers;
    uploadStagingBuffers.reserve(11u);

    m_fullRestPositions = createDefaultBufferWithDataRecorded(
        restPositions.data(),
        sizeof(Vec3) * restPositions.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_fullRestNormals = createDefaultBufferWithDataRecorded(
        restNormals.data(),
        sizeof(Vec3) * restNormals.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_fullRestTangents = createDefaultBufferWithDataRecorded(
        restTangents.data(),
        sizeof(Vec3) * restTangents.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_fullInfluenceRanges = createDefaultBufferWithDataRecorded(
        influenceRanges.data(),
        sizeof(GpuInfluenceRange) * influenceRanges.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_fullInfluences = createDefaultBufferWithDataRecorded(
        influenceItems.data(),
        sizeof(GpuInfluenceItem) * influenceItems.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_fullRasterVertexBuffer = createDefaultBufferWithDataRecorded(
        rasterVertices.data(),
        sizeof(FullRasterVertex) * rasterVertices.size(),
        D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER,
        uploadStagingBuffers);
    m_fullMeshIndexBuffer = createDefaultBufferWithDataRecorded(
        sourceIndices.data(),
        sizeof(uint32_t) * sourceIndices.size(),
        D3D12_RESOURCE_STATE_INDEX_BUFFER |
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_fullNormalTriangles = createDefaultBufferWithDataRecorded(
        normalTriangles.data(),
        sizeof(GpuNormalTriangle) * normalTriangles.size(),
        D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_fullSkinnedPositions = createDefaultBufferWithDataRecorded(
        initialPositions.data(),
        sizeof(Vec3) * initialPositions.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_fullSkinnedNormals = createDefaultBufferWithDataRecorded(
        initialNormals.data(),
        sizeof(Vec3) * initialNormals.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_fullSkinnedTangents = createDefaultBufferWithDataRecorded(
        initialTangents.data(),
        sizeof(Vec3) * initialTangents.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_fullSkinnedPositionState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    m_fullSkinnedNormalState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    m_fullSkinnedTangentState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;

    m_fullMeshBlases.resize(m_copyCount);
    std::vector<D3D12_RAYTRACING_INSTANCE_DESC> instanceDescs(m_copyCount);
    const uint32_t fullBlasProgressStride = std::max(
        1u,
        m_copyCount / 64u);
    for (uint32_t copyIndex = 0u; copyIndex < m_copyCount; ++copyIndex)
    {
        if ((copyIndex % fullBlasProgressStride) == 0u)
        {
            std::ostringstream status;
            status << "Recording updateable full-mesh BLAS " << copyIndex
                   << "/" << m_copyCount;
            const float fraction = static_cast<float>(copyIndex) /
                static_cast<float>(m_copyCount);
            reportStartupProgress(0.95f + 0.035f * fraction, status.str());
        }
        D3D12_RAYTRACING_GEOMETRY_DESC geometry = {};
        geometry.Type = D3D12_RAYTRACING_GEOMETRY_TYPE_TRIANGLES;
        geometry.Flags = D3D12_RAYTRACING_GEOMETRY_FLAG_OPAQUE;
        geometry.Triangles.VertexBuffer.StartAddress =
            m_fullSkinnedPositions.resource->GetGPUVirtualAddress() +
            static_cast<uint64_t>(copyIndex) * m_fullMeshVertexCount * sizeof(Vec3);
        geometry.Triangles.VertexBuffer.StrideInBytes = sizeof(Vec3);
        geometry.Triangles.VertexCount = m_fullMeshVertexCount;
        geometry.Triangles.VertexFormat = DXGI_FORMAT_R32G32B32_FLOAT;
        geometry.Triangles.IndexBuffer =
            m_fullMeshIndexBuffer.resource->GetGPUVirtualAddress();
        geometry.Triangles.IndexCount = m_fullMeshIndexCount;
        geometry.Triangles.IndexFormat = DXGI_FORMAT_R32_UINT;
        geometry.Triangles.Transform3x4 = 0u;

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
        inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL;
        inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
        inputs.NumDescs = 1u;
        inputs.pGeometryDescs = &geometry;
        inputs.Flags =
            D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_ALLOW_UPDATE |
            D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_BUILD;

        D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO info = {};
        m_device->GetRaytracingAccelerationStructurePrebuildInfo(&inputs, &info);
        validateAccelerationPrebuildInfo(info, "full source-mesh BLAS");

        FullMeshBlas& blas = m_fullMeshBlases[copyIndex];
        blas.initialBuildScratchSize = requiredInitialBuildScratchBytes(info);
        blas.updateScratchSize = alignedAccelerationStructureBytes(
            info.UpdateScratchDataSizeInBytes);
        blas.result = createBuffer(
            alignedAccelerationStructureBytes(info.ResultDataMaxSizeInBytes),
            D3D12_HEAP_TYPE_DEFAULT,
            D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
        const uint64_t requiredSharedScratch =
            requiredBuildOrUpdateScratchBytes(info);
        if (!m_fullMeshBlasScratch.resource ||
            m_fullMeshBlasScratch.size < requiredSharedScratch)
        {
            m_fullMeshBlasScratch = createBuffer(
                requiredSharedScratch,
                D3D12_HEAP_TYPE_DEFAULT,
                D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
                D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
        }

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
        build.Inputs = inputs;
        build.DestAccelerationStructureData =
            blas.result.resource->GetGPUVirtualAddress();
        build.ScratchAccelerationStructureData =
            m_fullMeshBlasScratch.resource->GetGPUVirtualAddress();
        m_commandList->BuildRaytracingAccelerationStructure(&build, 0u, nullptr);
        D3D12_RESOURCE_BARRIER blasBarriers[2] = {
            uavBarrier(blas.result.resource.Get()),
            uavBarrier(m_fullMeshBlasScratch.resource.Get())
        };
        m_commandList->ResourceBarrier(2u, blasBarriers);

        D3D12_RAYTRACING_INSTANCE_DESC& desc = instanceDescs[copyIndex];
        desc.Transform[0][0] = 1.0f;
        desc.Transform[1][1] = 1.0f;
        desc.Transform[2][2] = 1.0f;
        desc.InstanceID = copyIndex;
        desc.InstanceMask = 0xffu;
        desc.InstanceContributionToHitGroupIndex = 0u;
        desc.Flags = D3D12_RAYTRACING_INSTANCE_FLAG_NONE;
        desc.AccelerationStructure =
            blas.result.resource->GetGPUVirtualAddress();
    }

    m_fullMeshInstanceDescs = createDefaultBufferWithDataRecorded(
        instanceDescs.data(),
        sizeof(D3D12_RAYTRACING_INSTANCE_DESC) * instanceDescs.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);

    reportStartupProgress(0.986f, "Submitting and finishing full-mesh BLAS builds");
    executeInitializationCommandsAndWait(
        "Close full-mesh geometry and BLAS initialization command list");

    m_fullRasterVertexBufferView.BufferLocation =
        m_fullRasterVertexBuffer.resource->GetGPUVirtualAddress();
    m_fullRasterVertexBufferView.SizeInBytes = static_cast<UINT>(
        sizeof(FullRasterVertex) * rasterVertices.size());
    m_fullRasterVertexBufferView.StrideInBytes = sizeof(FullRasterVertex);
    m_fullMeshIndexBufferView.BufferLocation =
        m_fullMeshIndexBuffer.resource->GetGPUVirtualAddress();
    m_fullMeshIndexBufferView.SizeInBytes = static_cast<UINT>(
        sizeof(uint32_t) * sourceIndices.size());
    m_fullMeshIndexBufferView.Format = DXGI_FORMAT_R32_UINT;
    m_fullMeshStaticGeometryBytes =
        m_fullRestPositions.size + m_fullRestNormals.size + m_fullRestTangents.size +
        m_fullInfluenceRanges.size + m_fullInfluences.size +
        m_fullRasterVertexBuffer.size + m_fullMeshIndexBuffer.size +
        m_fullNormalTriangles.size;

    std::cout
        << "Full source-mesh comparison resources: vertices="
        << m_fullMeshVertexCount
        << ", triangles=" << (m_fullMeshIndexCount / 3u)
        << ", independently updateable BLASes=" << m_fullMeshBlases.size()
        << ", shared BLAS scratch bytes=" << m_fullMeshBlasScratch.size
        << ", initial flags=ALLOW_UPDATE|PREFER_FAST_BUILD"
        << ", skinned output vertices=" << totalVertexCount
        << ", normal-mapped triangles=" << normalMappedTriangleCount
        << ", mixed-sign compatibility triangles=" << mixedTangentTriangleCount
        << " (DEFAULT heaps).\n";
}

void DxrRenderer::sampleBoneMatricesForCopy(
    uint32_t copyIndex,
    float playbackTime,
    float previousPlaybackTime)
{
    if (copyIndex >= m_copyCount)
        throw std::out_of_range("Pose-sampling worker received an invalid copy index.");
    if (m_cpuCurrentBoneMatrices.size() !=
            static_cast<std::size_t>(m_copyCount) * m_gpuBoneCount ||
        m_cpuPreviousBoneMatrices.size() !=
            static_cast<std::size_t>(m_copyCount) * m_gpuBoneCount)
    {
        throw std::runtime_error("Copy-major CPU bone output arrays are not initialized.");
    }

    const float currentTime = copyPlaybackTime(copyIndex, playbackTime);
    const float previousTime = copyPlaybackTime(copyIndex, previousPlaybackTime);
    const std::vector<GltfSkinning::SkinningAsset::Mat4> currentCpuBones =
        m_scene.skinningAsset.sampleBoneMatrices(currentTime);
    const std::vector<GltfSkinning::SkinningAsset::Mat4> previousCpuBones =
        m_scene.skinningAsset.sampleBoneMatrices(previousTime);
    const Vec3& copyTranslation = m_copyTranslations[copyIndex];
    const uint32_t boneBase = copyIndex * m_gpuBoneCount;

    auto convertCopyBones = [this, &copyTranslation](
        const std::vector<GltfSkinning::SkinningAsset::Mat4>& cpuBones,
        GpuBoneMatrix* destination)
    {
        for (uint32_t boneIndex = 0; boneIndex < m_gpuBoneCount; ++boneIndex)
        {
            GltfSkinning::SkinningAsset::Mat4 matrix = {};
            if (boneIndex < cpuBones.size())
            {
                matrix = cpuBones[boneIndex];
            }
            else
            {
                matrix.m[0] = matrix.m[5] = matrix.m[10] = matrix.m[15] = 1.0f;
            }

            // Copy placement is translation-only. Applying it to every
            // sampled bone matrix lets SkinCageCS write final world-space cage
            // vertices without another per-object transform buffer.
            matrix.m[12] += copyTranslation.x;
            matrix.m[13] += copyTranslation.y;
            matrix.m[14] += copyTranslation.z;

            destination[boneIndex].c0 = DirectX::XMFLOAT4(
                matrix.m[0], matrix.m[1], matrix.m[2], matrix.m[3]);
            destination[boneIndex].c1 = DirectX::XMFLOAT4(
                matrix.m[4], matrix.m[5], matrix.m[6], matrix.m[7]);
            destination[boneIndex].c2 = DirectX::XMFLOAT4(
                matrix.m[8], matrix.m[9], matrix.m[10], matrix.m[11]);
            destination[boneIndex].c3 = DirectX::XMFLOAT4(
                matrix.m[12], matrix.m[13], matrix.m[14], matrix.m[15]);
        }
    };

    convertCopyBones(
        currentCpuBones,
        m_cpuCurrentBoneMatrices.data() + boneBase);
    convertCopyBones(
        previousCpuBones,
        m_cpuPreviousBoneMatrices.data() + boneBase);
}

void DxrRenderer::uploadBoneMatricesForCurrentFrame(
    float playbackTime,
    float previousPlaybackTime)
{
    if (!m_scene.hasSkeletalPlayback())
        return;
    if (m_copyTranslations.size() != m_copyCount ||
        m_copyPhaseOffsetsSeconds.size() != m_copyCount)
    {
        throw std::runtime_error("Copy layout was not initialized before skeletal upload.");
    }
    if (!m_poseSamplingWorkers ||
        m_poseSamplingWorkers->workerCount() == 0u ||
        m_poseSamplingWorkers->workerCount() >
            m_poseSamplingWorkers->reportedHardwareThreads() ||
        m_poseSamplingWorkers->backgroundWorkerCount() + 1u !=
            m_poseSamplingWorkers->workerCount())
    {
        throw std::runtime_error(
            "The hardware-capped pose-sampling worker pool is not valid.");
    }

    const uint32_t totalBoneMatrixCount = checkedProductU32(
        m_copyCount, m_gpuBoneCount, "Copy-major bone matrix count");
    if (m_cpuCurrentBoneMatrices.size() != totalBoneMatrixCount ||
        m_cpuPreviousBoneMatrices.size() != totalBoneMatrixCount)
    {
        throw std::runtime_error("Copy-major CPU bone arrays have an invalid size.");
    }

    // Logical copies are distributed over a persistent hardware-capped pool.
    // Each logical job samples current and previous poses sequentially and writes
    // only that object's copy-major matrix slice.
    m_poseSamplingWorkers->run(
        m_copyCount,
        [this, playbackTime, previousPlaybackTime](uint32_t copyIndex)
        {
            sampleBoneMatricesForCopy(
                copyIndex,
                playbackTime,
                previousPlaybackTime);
        });

    GpuAnimationConstants constants;
    constants.vertexCount = static_cast<uint32_t>(m_scene.restVertices.size());
    constants.tetCount = static_cast<uint32_t>(m_scene.tets.size());
    constants.compactInstanceCount = static_cast<uint32_t>(m_blases.size());
    constants.boneCount = m_gpuBoneCount;
    constants.microVertexCount = m_totalMicroVertexCount;
    constants.copyCount = m_copyCount;
    constants.totalCageVertexCount = m_totalAnimatedCageVertexCount;
    constants.totalInstanceCount = m_totalTetInstanceCount;
    // The shared shader ABI retains these slots; this affine-only producer
    // always disables direct mini-mesh and quality-fallback dispatch.
    constants.totalMicroVertexCount = 0u;
    constants.dynamicFallbackEnabled = 0u;
    constants.tetQualityFallbackEnabled = 0u;
    constants.reconstructionErrorThreshold = std::numeric_limits<float>::infinity();
    constants.minimumTetVolumeRatio = 1.0e-4f;
    constants.minimumTetShapeRatio = 1.0e-3f;

    const uint64_t currentBoneBytes =
        sizeof(GpuBoneMatrix) * m_cpuCurrentBoneMatrices.size();
    const uint64_t previousBoneBytes =
        sizeof(GpuBoneMatrix) * m_cpuPreviousBoneMatrices.size();
    writeUploadBuffer(
        m_gpuAnimationConstantsUpload[m_frameIndex],
        &constants,
        sizeof(constants),
        "Map GPU animation-constant staging buffer");
    writeUploadBuffer(
        m_gpuBoneMatricesUpload[m_frameIndex],
        m_cpuCurrentBoneMatrices.data(),
        currentBoneBytes,
        "Map current copy-major bone staging buffer");
    writeUploadBuffer(
        m_gpuPrevBoneMatricesUpload[m_frameIndex],
        m_cpuPreviousBoneMatrices.data(),
        previousBoneBytes,
        "Map previous copy-major bone staging buffer");

    recordUploadToDefault(
        m_gpuAnimationConstants,
        m_gpuAnimationConstantsState,
        m_gpuAnimationConstantsUpload[m_frameIndex],
        sizeof(constants),
        D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);
    recordUploadToDefault(
        m_gpuBoneMatrices,
        m_gpuBoneMatricesState,
        m_gpuBoneMatricesUpload[m_frameIndex],
        currentBoneBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    recordUploadToDefault(
        m_gpuPrevBoneMatrices,
        m_gpuPrevBoneMatricesState,
        m_gpuPrevBoneMatricesUpload[m_frameIndex],
        previousBoneBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
}

void DxrRenderer::transitionInstanceDescBuffer(D3D12_RESOURCE_STATES newState)
{
    if (!m_gpuInstanceDescs.resource || m_gpuInstanceDescState == newState)
        return;
    D3D12_RESOURCE_BARRIER b = transitionBarrier(m_gpuInstanceDescs.resource.Get(), m_gpuInstanceDescState, newState);
    m_commandList->ResourceBarrier(1, &b);
    m_gpuInstanceDescState = newState;
}

void DxrRenderer::transitionGpuInverseTransposeBuffer(
    D3D12_RESOURCE_STATES newState)
{
    if (!m_gpuInverseTransposeMatrices.resource ||
        m_gpuInverseTransposeState == newState)
    {
        return;
    }
    D3D12_RESOURCE_BARRIER barrier = transitionBarrier(
        m_gpuInverseTransposeMatrices.resource.Get(),
        m_gpuInverseTransposeState,
        newState);
    m_commandList->ResourceBarrier(1, &barrier);
    m_gpuInverseTransposeState = newState;
}

void DxrRenderer::transitionCageMotionBuffers(D3D12_RESOURCE_STATES newState)
{
    D3D12_RESOURCE_BARRIER barriers[3] = {};
    UINT count = 0;
    if (m_gpuSkinnedVertices.resource && m_gpuSkinnedVertexState != newState)
    {
        barriers[count++] = transitionBarrier(
            m_gpuSkinnedVertices.resource.Get(),
            m_gpuSkinnedVertexState,
            newState);
        m_gpuSkinnedVertexState = newState;
    }
    if (m_gpuPrevSkinnedVertices.resource && m_gpuPrevSkinnedVertexState != newState)
    {
        barriers[count++] = transitionBarrier(
            m_gpuPrevSkinnedVertices.resource.Get(),
            m_gpuPrevSkinnedVertexState,
            newState);
        m_gpuPrevSkinnedVertexState = newState;
    }
    if (count != 0)
        m_commandList->ResourceBarrier(count, barriers);
}

void DxrRenderer::transitionFullMeshSkinnedBuffers(
    D3D12_RESOURCE_STATES newState)
{
    D3D12_RESOURCE_BARRIER barriers[3] = {};
    UINT count = 0u;
    if (m_fullSkinnedPositions.resource &&
        m_fullSkinnedPositionState != newState)
    {
        barriers[count++] = transitionBarrier(
            m_fullSkinnedPositions.resource.Get(),
            m_fullSkinnedPositionState,
            newState);
        m_fullSkinnedPositionState = newState;
    }
    if (m_fullSkinnedNormals.resource &&
        m_fullSkinnedNormalState != newState)
    {
        barriers[count++] = transitionBarrier(
            m_fullSkinnedNormals.resource.Get(),
            m_fullSkinnedNormalState,
            newState);
        m_fullSkinnedNormalState = newState;
    }
    if (m_fullSkinnedTangents.resource &&
        m_fullSkinnedTangentState != newState)
    {
        barriers[count++] = transitionBarrier(
            m_fullSkinnedTangents.resource.Get(),
            m_fullSkinnedTangentState,
            newState);
        m_fullSkinnedTangentState = newState;
    }
    if (count != 0u)
        m_commandList->ResourceBarrier(count, barriers);
}

DxrRenderer::GpuInfluenceRange DxrRenderer::appendSourceSkinInfluences(
    std::vector<GpuInfluenceItem>& items,
    const std::vector<GltfSkinning::Influence>& influences,
    bool skinTangent) const
{
    if (items.size() > UINT32_MAX) throw std::runtime_error("Normal-skin influence offset exceeds uint32.");
    GpuInfluenceRange range;
    range.offset = static_cast<uint32_t>(items.size());
    for (const auto& influence : influences)
    {
        if (!std::isfinite(influence.weight) || influence.weight < 0.0f || influence.boneID < 0 ||
            static_cast<uint32_t>(influence.boneID) >= m_scene.skinningAsset.boneCount())
            throw std::runtime_error("Invalid source/fragment normal-skin influence.");
        if (influence.weight == 0.0f) continue;
        GpuInfluenceItem item;
        item.boneID = static_cast<uint32_t>(influence.boneID);
        item.weight = influence.weight;
        items.push_back(item);
    }
    if (items.size() == range.offset)
        throw std::runtime_error("Normal skinning requires positive bone weights.");
    const auto count = items.size() - range.offset;
    if (count > 0x7fffffffu || items.size() > UINT32_MAX)
        throw std::runtime_error("Normal-skin influence count exceeds uint32.");
    range.count = static_cast<uint32_t>(count) | (skinTangent ? 0x80000000u : 0u);
    return range;
}

void DxrRenderer::dispatchFullMeshSkinning(bool attributesOnly)
{
    if (!fullMeshModeAvailable())
        throw std::runtime_error("Full-mesh skinning was requested without full-mesh resources.");

    const uint32_t totalVertexCount = checkedProductU32(
        m_copyCount,
        m_fullMeshVertexCount,
        "Copy-major full-mesh skin dispatch count");
    const uint32_t dispatchGroupsX =
        (m_fullMeshVertexCount + 127u) / 128u;
    const uint32_t dispatchGroupsY = m_copyCount;
    if (dispatchGroupsX > D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION ||
        dispatchGroupsY > D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION)
    {
        throw std::runtime_error(
            "Full-mesh skinning exceeds the D3D12 two-dimensional Dispatch limit.");
    }

    transitionFullMeshSkinnedBuffers(D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    const uint32_t constants[4] = {
        m_fullMeshVertexCount,
        m_copyCount,
        m_gpuBoneCount,
        totalVertexCount
    };
    m_commandList->SetComputeRootSignature(m_fullMeshSkinRootSignature.Get());
    if (attributesOnly && !m_fullMeshNormalsSkinPso)
        throw std::runtime_error("Skinned tet normals require the source-attribute compute pipeline.");
    m_commandList->SetPipelineState(attributesOnly ? m_fullMeshNormalsSkinPso.Get() : m_fullMeshSkinPso.Get());
    m_commandList->SetComputeRoot32BitConstants(0u, 4u, constants, 0u);
    m_commandList->SetComputeRootShaderResourceView(
        1u, m_fullRestPositions.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        2u, m_fullRestNormals.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        3u, m_fullRestTangents.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        4u, m_fullInfluenceRanges.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        5u, m_fullInfluences.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        6u, m_gpuBoneMatrices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        7u, m_fullSkinnedPositions.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        8u, m_fullSkinnedNormals.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        9u, m_fullSkinnedTangents.resource->GetGPUVirtualAddress());
    if (dispatchGroupsX != 0u && dispatchGroupsY != 0u)
        m_commandList->Dispatch(dispatchGroupsX, dispatchGroupsY, 1u);

    D3D12_RESOURCE_BARRIER barriers[3] = {
        uavBarrier(m_fullSkinnedPositions.resource.Get()),
        uavBarrier(m_fullSkinnedNormals.resource.Get()),
        uavBarrier(m_fullSkinnedTangents.resource.Get())
    };
    m_commandList->ResourceBarrier(3u, barriers);
    if (!attributesOnly) recordGpuTimestamp(GpuTimestampPoint::CageSkinEnd);

    transitionFullMeshSkinnedBuffers(
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
}

void DxrRenderer::updateFullMeshBlases()
{
    if (m_fullMeshBlases.size() != m_copyCount ||
        !m_fullSkinnedPositions.resource || !m_fullMeshIndexBuffer.resource)
    {
        throw std::runtime_error("Full-mesh BLAS update resources are incomplete.");
    }

    for (uint32_t copyIndex = 0u; copyIndex < m_copyCount; ++copyIndex)
    {
        FullMeshBlas& blas = m_fullMeshBlases[copyIndex];
        if (!blas.result.resource || !m_fullMeshBlasScratch.resource ||
            m_fullMeshBlasScratch.size < blas.updateScratchSize)
        {
            throw std::runtime_error("Shared full-mesh BLAS update scratch/result resource is invalid.");
        }

        D3D12_RAYTRACING_GEOMETRY_DESC geometry = {};
        geometry.Type = D3D12_RAYTRACING_GEOMETRY_TYPE_TRIANGLES;
        geometry.Flags = D3D12_RAYTRACING_GEOMETRY_FLAG_OPAQUE;
        geometry.Triangles.VertexBuffer.StartAddress =
            m_fullSkinnedPositions.resource->GetGPUVirtualAddress() +
            static_cast<uint64_t>(copyIndex) * m_fullMeshVertexCount * sizeof(Vec3);
        geometry.Triangles.VertexBuffer.StrideInBytes = sizeof(Vec3);
        geometry.Triangles.VertexCount = m_fullMeshVertexCount;
        geometry.Triangles.VertexFormat = DXGI_FORMAT_R32G32B32_FLOAT;
        geometry.Triangles.IndexBuffer =
            m_fullMeshIndexBuffer.resource->GetGPUVirtualAddress();
        geometry.Triangles.IndexCount = m_fullMeshIndexCount;
        geometry.Triangles.IndexFormat = DXGI_FORMAT_R32_UINT;

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
        inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL;
        inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
        inputs.NumDescs = 1u;
        inputs.pGeometryDescs = &geometry;
        inputs.Flags =
            D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_ALLOW_UPDATE |
            D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_BUILD |
            D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PERFORM_UPDATE;

        const D3D12_GPU_VIRTUAL_ADDRESS accelerationStructureAddress =
            blas.result.resource->GetGPUVirtualAddress();
        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
        build.Inputs = inputs;
        // Required benchmark contract: update every object's BLAS in place.
        build.SourceAccelerationStructureData = accelerationStructureAddress;
        build.DestAccelerationStructureData = accelerationStructureAddress;
        build.ScratchAccelerationStructureData =
            m_fullMeshBlasScratch.resource->GetGPUVirtualAddress();
        m_commandList->BuildRaytracingAccelerationStructure(&build, 0u, nullptr);
        D3D12_RESOURCE_BARRIER barriers[2] = {
            uavBarrier(blas.result.resource.Get()),
            uavBarrier(m_fullMeshBlasScratch.resource.Get())
        };
        m_commandList->ResourceBarrier(2u, barriers);
    }

    recordGpuTimestamp(GpuTimestampPoint::AffineDescriptorsEnd);
    // These two intervals are intentionally near zero in full mode. Keeping the
    // same ordered timestamp partition makes the HUD directly comparable.
    recordGpuTimestamp(GpuTimestampPoint::DynamicTetEnd);
    recordGpuTimestamp(GpuTimestampPoint::AsInputsReadyEnd);
}

void DxrRenderer::buildFullMeshTlas()
{
    if (!m_fullMeshInstanceDescs.resource || m_fullMeshBlases.empty())
        throw std::runtime_error("Full-mesh TLAS instance data is unavailable.");

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
    inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL;
    inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
    inputs.InstanceDescs =
        m_fullMeshInstanceDescs.resource->GetGPUVirtualAddress();
    inputs.NumDescs = m_copyCount;
    inputs.Flags =
        D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_TRACE;

    D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO info = {};
    m_device->GetRaytracingAccelerationStructurePrebuildInfo(&inputs, &info);
    validateAccelerationPrebuildInfo(info, "full-mesh TLAS");
    const uint64_t resultBytes = alignedAccelerationStructureBytes(
        info.ResultDataMaxSizeInBytes);
    const uint64_t scratchBytes = requiredInitialBuildScratchBytes(info);
    if (!m_fullTlasResult.resource || m_fullTlasResult.size < resultBytes)
    {
        m_fullTlasResult = createBuffer(
            resultBytes,
            D3D12_HEAP_TYPE_DEFAULT,
            D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    }
    if (!m_fullTlasScratch.resource || m_fullTlasScratch.size < scratchBytes)
    {
        m_fullTlasScratch = createBuffer(
            scratchBytes,
            D3D12_HEAP_TYPE_DEFAULT,
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    }

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
    build.Inputs = inputs;
    build.DestAccelerationStructureData =
        m_fullTlasResult.resource->GetGPUVirtualAddress();
    build.ScratchAccelerationStructureData =
        m_fullTlasScratch.resource->GetGPUVirtualAddress();
    m_commandList->BuildRaytracingAccelerationStructure(&build, 0u, nullptr);
    D3D12_RESOURCE_BARRIER barrier = uavBarrier(m_fullTlasResult.resource.Get());
    m_commandList->ResourceBarrier(1u, &barrier);
}

void DxrRenderer::dispatchGpuCageUpdate()
{
    if (!m_scene.hasSkeletalPlayback())
        return;

    // Skin current/previous cage corners, generate affine instance descriptors
    // and cached inverse-transpose matrices, then rebuild the tet TLAS.
    transitionInstanceDescBuffer(D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    transitionGpuInverseTransposeBuffer(D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
    transitionCageMotionBuffers(D3D12_RESOURCE_STATE_UNORDERED_ACCESS);

    if (m_gpuTetRenderModes.resource &&
        m_gpuTetRenderModeState != D3D12_RESOURCE_STATE_UNORDERED_ACCESS)
    {
        D3D12_RESOURCE_BARRIER barrier = transitionBarrier(
            m_gpuTetRenderModes.resource.Get(),
            m_gpuTetRenderModeState,
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
        m_commandList->ResourceBarrier(1, &barrier);
        m_gpuTetRenderModeState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    }

    m_commandList->SetComputeRootSignature(m_tetUpdateRootSignature.Get());
    m_commandList->SetComputeRootConstantBufferView(
        CageRootConstants, m_gpuAnimationConstants.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        CageRootRestVertices, m_gpuRestVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        CageRootInfluenceRanges, m_gpuInfluenceRanges.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        CageRootInfluences, m_gpuInfluences.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        CageRootBones, m_gpuBoneMatrices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        CageRootTets, m_gpuTets.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        CageRootInstances, m_gpuInstanceInfos.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        CageRootPreviousBones, m_gpuPrevBoneMatrices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        CageRootErrors, m_gpuTetReconstructionErrors.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootShaderResourceView(
        CageRootQuality, m_gpuTetQualityCandidates.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        CageRootCurrentVertices, m_gpuSkinnedVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        CageRootDescriptors, m_gpuInstanceDescs.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        CageRootPreviousVertices, m_gpuPrevSkinnedVertices.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        CageRootModes, m_gpuTetRenderModes.resource->GetGPUVirtualAddress());
    m_commandList->SetComputeRootUnorderedAccessView(
        CageRootInverseTranspose, m_gpuInverseTransposeMatrices.resource->GetGPUVirtualAddress());

    const uint32_t vertexGroups =
        (m_totalAnimatedCageVertexCount + 127u) / 128u;
    if (vertexGroups > D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION)
        throw std::runtime_error("Copy-major cage skinning exceeds the D3D12 Dispatch X limit.");
    m_commandList->SetPipelineState(m_skinCagePso.Get());
    if (vertexGroups > 0u)
        m_commandList->Dispatch(vertexGroups, 1, 1);

    D3D12_RESOURCE_BARRIER cageBarriers[2] = {
        uavBarrier(m_gpuSkinnedVertices.resource.Get()),
        uavBarrier(m_gpuPrevSkinnedVertices.resource.Get())
    };
    m_commandList->ResourceBarrier(2, cageBarriers);
    recordGpuTimestamp(GpuTimestampPoint::CageSkinEnd);

    // BuildInstanceDescsCS is the authoritative affine-descriptor producer for
    // skeletal playback. There is one compute invocation for every copy/tet
    // pair; the CPU neither constructs nor patches these 64-byte descriptors.
    constexpr uint32_t InstanceDescriptorThreadsPerGroup = 128u;
    const uint32_t expectedInstanceCount = checkedProductU32(
        m_copyCount,
        static_cast<uint32_t>(m_blases.size()),
        "GPU copy/tet descriptor count");
    if (m_totalTetInstanceCount != expectedInstanceCount)
        throw std::runtime_error("GPU affine-descriptor count does not match copyCount * compactTetCount.");
    if (!m_buildInstancesPso || !m_gpuInstanceDescs.resource ||
        !m_gpuInverseTransposeMatrices.resource)
    {
        throw std::runtime_error(
            "GPU affine-descriptor or inverse-transpose compute resources are missing.");
    }
    if (m_gpuInstanceDescs.heapType != D3D12_HEAP_TYPE_DEFAULT ||
        m_gpuInverseTransposeMatrices.heapType != D3D12_HEAP_TYPE_DEFAULT)
    {
        throw std::runtime_error(
            "GPU affine descriptors and inverse-transpose matrices must reside in DEFAULT heaps.");
    }

    const uint32_t instanceGroups =
        (m_totalTetInstanceCount + InstanceDescriptorThreadsPerGroup - 1u) /
        InstanceDescriptorThreadsPerGroup;
    if (instanceGroups > D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION)
        throw std::runtime_error("Copy-major instance generation exceeds the D3D12 Dispatch X limit.");

    if (m_frameCounter == 0u)
    {
        std::cout
            << "GPU affine descriptor generation: BuildInstanceDescsCS, descriptors="
            << m_totalTetInstanceCount
            << ", threads-per-group=" << InstanceDescriptorThreadsPerGroup
            << ", dispatch-groups=" << instanceGroups
            << ", outputs=DEFAULT-heap TLAS descriptors + cached inverse-transpose matrices"
            << " ("
            << (sizeof(GpuInverseTranspose3x3) *
                static_cast<uint64_t>(m_totalTetInstanceCount))
            << " bytes)\n";
    }

    m_commandList->SetPipelineState(m_buildInstancesPso.Get());
    if (instanceGroups > 0u)
        m_commandList->Dispatch(instanceGroups, 1, 1);

    D3D12_RESOURCE_BARRIER instanceBarriers[3] = {
        uavBarrier(m_gpuInstanceDescs.resource.Get()),
        uavBarrier(m_gpuTetRenderModes.resource.Get()),
        uavBarrier(m_gpuInverseTransposeMatrices.resource.Get())
    };
    m_commandList->ResourceBarrier(3, instanceBarriers);
    recordGpuTimestamp(GpuTimestampPoint::AffineDescriptorsEnd);

    recordGpuTimestamp(GpuTimestampPoint::DynamicTetEnd);

    transitionInstanceDescBuffer(D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    transitionGpuInverseTransposeBuffer(D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    transitionCageMotionBuffers(D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    if (m_gpuTetRenderModeState != D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE)
    {
        D3D12_RESOURCE_BARRIER barrier = transitionBarrier(
            m_gpuTetRenderModes.resource.Get(),
            m_gpuTetRenderModeState,
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
        m_commandList->ResourceBarrier(1, &barrier);
        m_gpuTetRenderModeState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    }
    recordGpuTimestamp(GpuTimestampPoint::AsInputsReadyEnd);
}

void DxrRenderer::buildOrUpdateTlasFromGpuInstances()
{
    if (!m_scene.hasSkeletalPlayback())
        return;

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
    inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL;
    inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
    inputs.InstanceDescs = m_gpuInstanceDescs.resource->GetGPUVirtualAddress();
    inputs.NumDescs = m_totalTetInstanceCount;
    inputs.Flags = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_TRACE;

    D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO info = {};
    m_device->GetRaytracingAccelerationStructurePrebuildInfo(&inputs, &info);
    validateAccelerationPrebuildInfo(info, "GPU-generated TLAS");
    const uint64_t tlasResultBytes = alignTo(info.ResultDataMaxSizeInBytes, D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT);
    const uint64_t tlasScratchBytes = requiredInitialBuildScratchBytes(info);
    if (!m_tlasResult.resource || m_tlasResult.size < tlasResultBytes)
        m_tlasResult = createBuffer(tlasResultBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    if (!m_tlasScratch.resource || m_tlasScratch.size < tlasScratchBytes)
        m_tlasScratch = createBuffer(tlasScratchBytes, D3D12_HEAP_TYPE_DEFAULT, D3D12_RESOURCE_STATE_UNORDERED_ACCESS, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
    build.Inputs = inputs;
    build.DestAccelerationStructureData = m_tlasResult.resource->GetGPUVirtualAddress();
    build.ScratchAccelerationStructureData = m_tlasScratch.resource->GetGPUVirtualAddress();

    m_commandList->BuildRaytracingAccelerationStructure(&build, 0, nullptr);
    D3D12_RESOURCE_BARRIER barrier = uavBarrier(m_tlasResult.resource.Get());
    m_commandList->ResourceBarrier(1, &barrier);

    // Audit the tet path after its first TLAS allocation. The full path is
    // audited independently after its first full TLAS build, including when
    // the application starts in tet mode and switches later.
    if (!m_tetGpuLocalAuditCompleted)
    {
        validateGpuLocalResourcePolicy();
        m_tetGpuLocalAuditCompleted = true;
    }
}

void DxrRenderer::createShaderTable()
{
    const uint32_t identifierSize = D3D12_SHADER_IDENTIFIER_SIZE_IN_BYTES;
    // Each record is a separate one-entry table. Their start addresses need
    // table alignment; record alignment alone puts the miss table at +32.
    m_shaderTableRecordStride = static_cast<uint32_t>(alignTo(
        identifierSize,
        D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT));
    const uint32_t tableSize = static_cast<uint32_t>(alignTo(
        static_cast<uint64_t>(m_shaderTableRecordStride) * 3ull,
        D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT));
    std::vector<uint8_t> data(tableSize, 0u);

    auto copyIdentifier = [&](uint32_t record, const wchar_t* exportName)
    {
        const void* identifier = m_rtStateProperties->GetShaderIdentifier(exportName);
        if (!identifier)
            throw std::runtime_error("Shadow shader identifier was not found.");
        std::memcpy(
            data.data() + static_cast<std::size_t>(record) * m_shaderTableRecordStride,
            identifier,
            identifierSize);
    };
    copyIdentifier(0u, L"ShadowRayGen");
    copyIdentifier(1u, L"ShadowMiss");
    copyIdentifier(2u, L"ShadowHitGroup");

    m_shaderTable = createDefaultBufferWithDataImmediate(
        data.data(),
        data.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
}

void DxrRenderer::buildStaticBlases()
{
    static_assert(
        sizeof(Triangle) == sizeof(uint32_t) * 3u,
        "DXR mini-mesh index arena requires tightly packed uint3 triangles.");

    std::vector<GpuBuffer> scratchBuffers;
    std::vector<GpuBuffer> uploadStagingBuffers;
    std::vector<Vec3> staticLocalVertices;
    std::vector<Triangle> staticLocalTriangles;

    if (m_scene.tetFaceNeighbors.size() != m_scene.tets.size())
        throw std::runtime_error("Tet-face adjacency must be built before GPU mini-mesh buffers are created.");
    if (m_scene.tets.size() > 0x10000000ull)
        throw std::runtime_error("Selective seam packing supports at most 2^28 tetrahedra.");

    m_blases.clear();
    m_blasTetIndices.clear();

    // First build the complete immutable source geometry on the CPU. All static
    // mini-BLASes then reference subranges of two shared DEFAULT-heap arenas.
    // This avoids both permanent UPLOAD-heap geometry and the 64 KiB committed-
    // resource granularity cost of one vertex and index allocation per tet.
    const std::size_t tetProgressStride = std::max<std::size_t>(
        1u,
        m_scene.tets.size() / 64u);
    for (uint32_t tetIndex = 0; tetIndex < m_scene.tets.size(); ++tetIndex)
    {
        if (static_cast<std::size_t>(tetIndex) % tetProgressStride == 0u)
        {
            std::ostringstream status;
            status << "Packing clipped-fragment geometry " << tetIndex
                   << "/" << m_scene.tets.size() << " tets";
            const float fraction = m_scene.tets.empty()
                ? 1.0f
                : static_cast<float>(tetIndex) /
                    static_cast<float>(m_scene.tets.size());
            reportStartupProgress(0.50f + 0.04f * fraction, status.str());
        }
        const MicroMesh& mesh = m_scene.microMeshes[tetIndex];
        if (mesh.vertices.empty() || mesh.triangles.empty())
            continue;
        if (mesh.sharedBorderFaceMask.size() != mesh.vertices.size())
            throw std::runtime_error("Mini-mesh selective seam mask does not match its vertex count.");

        const std::size_t maximumUint32 =
            static_cast<std::size_t>(std::numeric_limits<uint32_t>::max());
        if (mesh.vertices.size() > maximumUint32 ||
            mesh.triangles.size() > maximumUint32 / 3u ||
            staticLocalVertices.size() > maximumUint32 - mesh.vertices.size() ||
            staticLocalTriangles.size() > maximumUint32 - mesh.triangles.size())
        {
            throw std::runtime_error(
                "Shared mini-mesh geometry arena exceeds uint32 indexing limits.");
        }

        const Tet& tet = m_scene.tets[tetIndex];
        const Vec3 restTetV0 =
            m_scene.restVertices[static_cast<std::size_t>(tet.v[0])];

        Blas blas;
        blas.vertexOffsetBytes =
            static_cast<uint64_t>(staticLocalVertices.size()) * sizeof(Vec3);
        blas.indexOffsetBytes =
            static_cast<uint64_t>(staticLocalTriangles.size()) * sizeof(Triangle);
        blas.vertexCount = static_cast<uint32_t>(mesh.vertices.size());
        blas.indexCount = static_cast<uint32_t>(mesh.triangles.size() * 3u);

        // Preserve the clipping overlap: localize exactly as the shared
        // reference helper does, without clamping/snapping exported positions.
        for (const Vec3& vertex : mesh.vertices)
            staticLocalVertices.push_back(vertex - restTetV0);
        staticLocalTriangles.insert(
            staticLocalTriangles.end(),
            mesh.triangles.begin(),
            mesh.triangles.end());

        m_blases.push_back(std::move(blas));
        m_blasTetIndices.push_back(tetIndex);
    }

    if (m_blases.empty())
        throw std::runtime_error("No non-empty micro-mesh BLASes were created.");
    if (m_blases.size() >
        static_cast<std::size_t>(std::numeric_limits<uint32_t>::max()))
    {
        throw std::runtime_error(
            "The compact non-empty-tet count exceeds uint32.");
    }

    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset command allocator for GPU-local static geometry");
    throwIfFailed(
        m_commandList->Reset(
            m_commandAllocators[m_frameIndex].Get(),
            nullptr),
        "Reset command list for GPU-local static geometry");

    m_staticMiniMeshVertexArena = createDefaultBufferWithDataRecorded(
        staticLocalVertices.data(),
        static_cast<uint64_t>(staticLocalVertices.size()) * sizeof(Vec3),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_staticMiniMeshIndexArena = createDefaultBufferWithDataRecorded(
        staticLocalTriangles.data(),
        static_cast<uint64_t>(staticLocalTriangles.size()) * sizeof(Triangle),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_staticMiniMeshGeometryBytes =
        static_cast<uint64_t>(staticLocalVertices.size()) * sizeof(Vec3) +
        static_cast<uint64_t>(staticLocalTriangles.size()) * sizeof(Triangle);

    // The source arenas are transitioned before these builds in the same direct
    // command list. They remain resident and are reused by every animated copy.
    scratchBuffers.reserve(m_blases.size());
    const std::size_t blasProgressStride = std::max<std::size_t>(
        1u,
        m_blases.size() / 64u);
    for (std::size_t blasIndex = 0;
         blasIndex < m_blases.size();
         ++blasIndex)
    {
        if (blasIndex % blasProgressStride == 0u)
        {
            std::ostringstream status;
            status << "Recording static mini-mesh BLAS " << blasIndex
                   << "/" << m_blases.size();
            const float fraction = static_cast<float>(blasIndex) /
                static_cast<float>(m_blases.size());
            reportStartupProgress(0.54f + 0.09f * fraction, status.str());
        }
        Blas& blas = m_blases[blasIndex];

        D3D12_RAYTRACING_GEOMETRY_DESC geometry = {};
        geometry.Type = D3D12_RAYTRACING_GEOMETRY_TYPE_TRIANGLES;
        geometry.Flags = D3D12_RAYTRACING_GEOMETRY_FLAG_OPAQUE;
        geometry.Triangles.VertexBuffer.StartAddress =
            m_staticMiniMeshVertexArena.resource->GetGPUVirtualAddress() +
            blas.vertexOffsetBytes;
        geometry.Triangles.VertexBuffer.StrideInBytes = sizeof(Vec3);
        geometry.Triangles.VertexCount = blas.vertexCount;
        geometry.Triangles.VertexFormat = DXGI_FORMAT_R32G32B32_FLOAT;
        geometry.Triangles.IndexBuffer =
            m_staticMiniMeshIndexArena.resource->GetGPUVirtualAddress() +
            blas.indexOffsetBytes;
        geometry.Triangles.IndexCount = blas.indexCount;
        geometry.Triangles.IndexFormat = DXGI_FORMAT_R32_UINT;

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
        inputs.Type =
            D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_BOTTOM_LEVEL;
        inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
        inputs.NumDescs = 1;
        inputs.pGeometryDescs = &geometry;
        inputs.Flags =
            D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_TRACE;

        D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO info = {};
        m_device->GetRaytracingAccelerationStructurePrebuildInfo(
            &inputs,
            &info);
        validateAccelerationPrebuildInfo(info, "static mini-mesh BLAS");
        blas.result = createBuffer(
            alignTo(
                info.ResultDataMaxSizeInBytes,
                D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT),
            D3D12_HEAP_TYPE_DEFAULT,
            D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
        scratchBuffers.push_back(createBuffer(
            requiredInitialBuildScratchBytes(info),
            D3D12_HEAP_TYPE_DEFAULT,
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS));

        D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
        build.Inputs = inputs;
        build.DestAccelerationStructureData =
            blas.result.resource->GetGPUVirtualAddress();
        build.ScratchAccelerationStructureData =
            scratchBuffers.back().resource->GetGPUVirtualAddress();
        m_commandList->BuildRaytracingAccelerationStructure(
            &build,
            0,
            nullptr);
        D3D12_RESOURCE_BARRIER barrier =
            uavBarrier(blas.result.resource.Get());
        m_commandList->ResourceBarrier(1, &barrier);
    }

    const uint32_t compactTetCount =
        static_cast<uint32_t>(m_blases.size());
    const uint32_t cageVertexCount =
        static_cast<uint32_t>(m_scene.restVertices.size());
    const uint32_t tetCount = static_cast<uint32_t>(m_scene.tets.size());
    m_totalAnimatedCageVertexCount = checkedProductU32(
        m_copyCount,
        cageVertexCount,
        "Copy-major cage vertex count");
    m_totalTetInstanceCount = checkedProductU32(
        m_copyCount,
        compactTetCount,
        "Copy-major TLAS instance count");
    m_totalTetStateCount = checkedProductU32(
        m_copyCount,
        tetCount,
        "Copy-major tet-state count");
    if (m_totalTetInstanceCount > 0x00ffffffu)
    {
        throw std::runtime_error(
            "The copy-major tet instance count exceeds the 24-bit DXR InstanceID range.");
    }

    m_totalMicroVertexCount = static_cast<uint32_t>(staticLocalVertices.size());

    std::vector<float> tetReconstructionErrors =
        m_scene.tetReconstructionErrors;
    if (tetReconstructionErrors.size() < m_scene.tets.size())
        tetReconstructionErrors.resize(m_scene.tets.size(), 0.0f);
    if (tetReconstructionErrors.empty())
        tetReconstructionErrors.push_back(0.0f);
    m_gpuTetReconstructionErrors = createDefaultBufferWithDataRecorded(
        tetReconstructionErrors.data(),
        sizeof(float) * tetReconstructionErrors.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);

    const std::size_t qualityCandidateCount =
        std::max<std::size_t>(1u, m_totalTetStateCount);
    std::vector<uint32_t> qualityCandidates(qualityCandidateCount, 0u);
    const uint64_t qualityCandidateBytes =
        sizeof(uint32_t) * qualityCandidateCount;
    m_gpuTetQualityCandidates = createDefaultBufferWithDataRecorded(
        qualityCandidates.data(),
        qualityCandidateBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    std::vector<uint32_t> renderModes(
        std::max<std::size_t>(1u, m_totalTetStateCount),
        0u);
    m_gpuTetRenderModes = createDefaultBufferWithDataRecorded(
        renderModes.data(),
        sizeof(uint32_t) * renderModes.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers,
        D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    m_gpuTetRenderModeState =
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;

    reportStartupProgress(0.64f, "Submitting and finishing static BLAS builds");
    executeInitializationCommandsAndWait(
        "Close GPU-local static BLAS initialization command list");

    std::cout
        << "Static mini-mesh source arenas: vertices="
        << staticLocalVertices.size()
        << ", triangles=" << staticLocalTriangles.size()
        << ", GPU-local bytes=" << m_staticMiniMeshGeometryBytes
        << "\n";
}

void DxrRenderer::createTetRasterGeometry()
{
    if (m_blases.empty() || m_blasTetIndices.size() != m_blases.size())
        throw std::runtime_error(
            "Tet raster geometry requires the compact non-empty-tet BLAS list.");

    const std::vector<GltfSkinning::SourceTriangle>& sourceTriangles =
        m_scene.skinningAsset.sourceTriangles();
    const bool reconstructSourceColor = !sourceTriangles.empty();
    if (!reconstructSourceColor)
    {
        std::cout
            << "Warning: no GLB source-triangle table is available; tet raster "
               "vertices will use the neutral fallback base color.\n";
    }

    const auto& sourceRenderVertices = m_scene.skinningAsset.renderVertices();
    const auto& sourceRenderIndices = m_scene.skinningAsset.renderIndices();
    if (hasSkinnedNormalSource())
    {
        if (!m_scene.hasSkeletalPlayback() || !reconstructSourceColor ||
            sourceRenderIndices.size() / 3u != sourceTriangles.size() ||
            sourceRenderIndices.size() % 3u != 0u)
            throw std::runtime_error("Skinned tet normals require matching original GLB source/render triangles.");
        // Both adapters flatten the same mesh-node/primitive order. Verify the
        // correspondence before using source IDs as full-mesh attribute indices.
        for (std::size_t t = 0; t < sourceTriangles.size(); ++t)
            for (std::size_t c = 0; c < 3; ++c)
            {
                const uint32_t index = sourceRenderIndices[3u * t + c];
                if (index >= sourceRenderVertices.size())
                    throw std::runtime_error("Skinned normal source index is out of range.");
                const auto& expected = sourceTriangles[t].positions[c];
                const Vec3 delta = sourceRenderVertices[index].position - expected;
                const float tolerance = 1.0e-6f * std::max(1.0f, SampleMath::length(expected));
                if (!isFiniteVec3(delta) || SampleMath::length(delta) > tolerance)
                    throw std::runtime_error("Skinned normal source/render triangle correspondence disagrees.");
            }
    }
    std::vector<TetSourceNormalBinding> sourceNormalBindings;
    if (hasSkinnedNormalSource()) sourceNormalBindings.reserve(m_totalMicroVertexCount);
    std::vector<TetRasterVertex> vertices;
    std::vector<uint32_t> indices;
    std::vector<GpuNormalTriangle> normalTriangles;
    vertices.reserve(m_totalMicroVertexCount);

    uint64_t expectedIndexCount = 0u;
    for (uint32_t tetIndex : m_blasTetIndices)
    {
        if (tetIndex >= m_scene.microMeshes.size())
            throw std::runtime_error("Raster tet index is outside the micro-mesh array.");
        expectedIndexCount +=
            static_cast<uint64_t>(m_scene.microMeshes[tetIndex].triangles.size()) * 3ull;
    }
    if (expectedIndexCount > std::numeric_limits<uint32_t>::max())
        throw std::runtime_error("Consolidated tet raster index count exceeds UINT32_MAX.");
    indices.reserve(static_cast<std::size_t>(expectedIndexCount));
    normalTriangles.reserve(static_cast<std::size_t>(expectedIndexCount / 3u));

    double maximumReconstructionError = 0.0;
    double maximumRelativeReconstructionError = 0.0;
    double maximumOutsideAmount = 0.0;
    uint64_t reconstructedColorVertexCount = 0u;
    uint64_t relaxedCorrespondenceVertexCount = 0u;
    uint64_t sourceTextureTriangleCount = 0u;
    uint64_t normalMappedTriangleCount = 0u;
    uint64_t mixedTangentTriangleCount = 0u;

    const GltfSkinning::LinearColor fallbackColor = {
        0.72f, 0.76f, 0.82f, 1.0f
    };

    const std::size_t rasterProgressStride = std::max<std::size_t>(
        1u,
        m_blasTetIndices.size() / 64u);
    for (std::size_t instanceIndex = 0;
         instanceIndex < m_blasTetIndices.size();
         ++instanceIndex)
    {
        if (instanceIndex % rasterProgressStride == 0u)
        {
            std::ostringstream status;
            status << "Reconstructing tet raster geometry " << instanceIndex
                   << "/" << m_blasTetIndices.size() << " mini-meshes";
            const float fraction = static_cast<float>(instanceIndex) /
                static_cast<float>(m_blasTetIndices.size());
            reportStartupProgress(0.65f + 0.04f * fraction, status.str());
        }
        const uint32_t tetIndex = m_blasTetIndices[instanceIndex];
        const MicroMesh& objectMesh = m_scene.microMeshes[tetIndex];
        MicroMesh localMesh = makeMicroMeshLocalToRestTetV0(m_scene, tetIndex);
        if (localMesh.vertices.empty() || localMesh.triangles.empty())
            throw std::runtime_error(
                "The compact BLAS list contains an empty raster mini-mesh.");
        if (localMesh.normals.size() != localMesh.vertices.size())
            localMesh.normals.assign(
                localMesh.vertices.size(),
                Vec3{ 0.0f, 1.0f, 0.0f });
        if (objectMesh.vertices.size() != localMesh.vertices.size() ||
            objectMesh.triangles.size() != localMesh.triangles.size())
        {
            throw std::runtime_error(
                "Rest-object and rest-tet-local mini-mesh topology differs.");
        }
        if (reconstructSourceColor &&
            objectMesh.sourceTriangleForTriangle.size() != objectMesh.triangles.size())
        {
            throw std::runtime_error(
                "GLB color reconstruction requires one st source-triangle ID per clipped triangle.");
        }

        // A clipped OBJ vertex may lie on a material or COLOR_0 seam and be
        // referenced by triangles with different source identities. Include the
        // source-triangle ID in the remap key so those discontinuities survive.
        std::unordered_map<uint64_t, uint32_t> vertexRemap;
        vertexRemap.reserve(localMesh.vertices.size());

        for (std::size_t triangleIndex = 0;
             triangleIndex < localMesh.triangles.size();
             ++triangleIndex)
        {
            const Triangle& triangle = localMesh.triangles[triangleIndex];
            const int sourceTriangleIndex = reconstructSourceColor
                ? objectMesh.sourceTriangleForTriangle[triangleIndex]
                : -1;
            const GltfSkinning::SourceTriangle* sourceTriangle = nullptr;
            GpuNormalTriangle gpuNormalTriangle;
            // With no source material table, retain the no-cull
            // primary visibility. A loaded glTF material overrides this below.
            gpuNormalTriangle.flags = NormalTriangleDoubleSided;
            if (reconstructSourceColor)
            {
                if (sourceTriangleIndex < 0 ||
                    static_cast<std::size_t>(sourceTriangleIndex) >= sourceTriangles.size())
                {
                    throw std::runtime_error(
                        "A clipped tet triangle references an invalid GLB source-triangle ID.");
                }
                sourceTriangle = &sourceTriangles[static_cast<std::size_t>(sourceTriangleIndex)];
                if (sourceTriangle->hasBaseColorTexture)
                    ++sourceTextureTriangleCount;

                gpuNormalTriangle.flags = sourceTriangle->doubleSided
                    ? NormalTriangleDoubleSided
                    : 0u;
                if (sourceTriangle->normalTextureIndex >= 0)
                {
                    if (!sourceTriangle->hasNormalMapVertexAttributes)
                    {
                        throw std::runtime_error(
                            "A clipped triangle's GLB material uses a normal texture without valid UV/tangent inputs.");
                    }
                    if (triangleIndex >=
                            objectMesh.normalMapAttributesPresentForTriangle.size() ||
                        objectMesh.normalMapAttributesPresentForTriangle[triangleIndex] == 0u)
                    {
                        throw std::runtime_error(
                            "A normal-mapped clipped triangle must provide explicit vt and tg attributes on every corner.");
                    }
                    const uint32_t descriptorIndex = static_cast<uint32_t>(
                        sourceTriangle->normalTextureIndex + 1);
                    if (descriptorIndex >= m_normalMapTextures.size())
                        throw std::runtime_error("Clipped triangle normal-texture descriptor index is out of range.");
                    gpuNormalTriangle.textureDescriptorIndex = descriptorIndex;
                    gpuNormalTriangle.normalScale = sourceTriangle->normalTextureScale;
                    gpuNormalTriangle.tangentHandedness =
                        static_cast<float>(sourceTriangle->tangentHandedness);
                    gpuNormalTriangle.flags |= NormalTriangleHasMap;

                    if (triangleIndex < objectMesh.tangentHandednessForTriangle.size())
                    {
                        const int exportedStatus =
                            objectMesh.tangentHandednessForTriangle[triangleIndex];
                        if (exportedStatus != 2)
                        {
                            if (exportedStatus != sourceTriangle->tangentHandedness)
                            {
                                throw std::runtime_error(
                                    "Fragment tf tangent status disagrees with the original GLB source triangle.");
                            }
                            gpuNormalTriangle.tangentHandedness =
                                static_cast<float>(exportedStatus);
                        }
                    }
                    if (gpuNormalTriangle.tangentHandedness != 0.0f)
                    {
                        for (uint32_t localVertex : triangle.i)
                        {
                            const float emittedHandedness =
                                objectMesh.tangents[localVertex].w;
                            if (std::fabs(
                                    emittedHandedness -
                                    gpuNormalTriangle.tangentHandedness) > 1.0e-4f)
                            {
                                throw std::runtime_error(
                                    "A conforming normal-mapped clipped triangle has non-unit or disagreeing emitted tangent signs.");
                            }
                        }
                    }
                    ++normalMappedTriangleCount;
                    if (gpuNormalTriangle.tangentHandedness == 0.0f)
                        ++mixedTangentTriangleCount;
                }
            }

            for (uint32_t localIndex : triangle.i)
            {
                if (localIndex >= localMesh.vertices.size())
                    throw std::runtime_error(
                        "A clipped tet raster triangle references an invalid local vertex.");

                const uint32_t sourceKey = sourceTriangleIndex >= 0
                    ? static_cast<uint32_t>(sourceTriangleIndex)
                    : 0xffffffffu;
                const uint64_t key =
                    (static_cast<uint64_t>(sourceKey) << 32u) |
                    static_cast<uint64_t>(localIndex);
                const auto found = vertexRemap.find(key);
                if (found != vertexRemap.end())
                {
                    indices.push_back(found->second);
                    continue;
                }

                if (vertices.size() >=
                    static_cast<std::size_t>(std::numeric_limits<uint32_t>::max()))
                {
                    throw std::runtime_error(
                        "Consolidated tet raster vertex count exceeds UINT32_MAX.");
                }

                const Vec3 rawNormal = localMesh.normals[localIndex];
                const bool normalMapped =
                    sourceTriangle && sourceTriangle->normalTextureIndex >= 0;
                const float rawNormalLengthSquared =
                    SampleMath::dot(rawNormal, rawNormal);
                if (normalMapped &&
                    (!isFiniteVec3(rawNormal) ||
                     !std::isfinite(rawNormalLengthSquared) ||
                     rawNormalLengthSquared <= 1.0e-20f))
                {
                    throw std::runtime_error(
                        "A normal-mapped clipped vertex has an invalid normal.");
                }
                Vec3 normal = SampleMath::normalize(rawNormal);
                if (!isFiniteVec3(normal) ||
                    SampleMath::dot(normal, normal) <= 1.0e-20f)
                    normal = { 0.0f, 1.0f, 0.0f };

                TetSourceNormalBinding sourceNormalBinding;
                GltfSkinning::LinearColor baseColor = fallbackColor;
                GltfSkinning::TexCoord2 texcoord = {};
                Vec3 tangent = { 1.0f, 0.0f, 0.0f };
                if (sourceTriangle)
                {
                    const BarycentricResult barycentrics = projectedBarycentrics(
                        objectMesh.vertices[localIndex],
                        sourceTriangle->positions);
                    if (hasSkinnedNormalSource())
                        for (std::size_t c = 0; c < 3; ++c)
                        {
                            sourceNormalBinding.sourceVertices[c] = sourceRenderIndices[
                                3u * static_cast<std::size_t>(sourceTriangleIndex) + c];
                            sourceNormalBinding.barycentric[c] = static_cast<float>(barycentrics.weight[c]);
                        }
                    maximumReconstructionError = std::max(
                        maximumReconstructionError,
                        barycentrics.reconstructionError);
                    maximumOutsideAmount = std::max(
                        maximumOutsideAmount,
                        barycentrics.outsideAmount);

                    const Vec3 sourceEdge0 =
                        sourceTriangle->positions[1] - sourceTriangle->positions[0];
                    const Vec3 sourceEdge1 =
                        sourceTriangle->positions[2] - sourceTriangle->positions[0];
                    const float sourceScale = std::max({
                        SampleMath::length(sourceEdge0),
                        SampleMath::length(sourceEdge1),
                        SampleMath::length(
                            sourceTriangle->positions[2] - sourceTriangle->positions[1]),
                        1.0e-5f });
                    const double sourceScaleDouble =
                        static_cast<double>(sourceScale);
                    const double relativePositionError =
                        barycentrics.reconstructionError / sourceScaleDouble;
                    maximumRelativeReconstructionError = std::max(
                        maximumRelativeReconstructionError,
                        relativePositionError);

                    const double strictPositionTolerance = std::max(
                        kStrictSourcePositionAbsoluteTolerance,
                        sourceScaleDouble * kStrictSourcePositionRelativeTolerance);
                    const double acceptedPositionTolerance = std::max(
                        kAcceptedSourcePositionAbsoluteTolerance,
                        sourceScaleDouble * kAcceptedSourcePositionRelativeTolerance);

                    const bool usesRelaxedNumericalTolerance =
                        barycentrics.reconstructionError > strictPositionTolerance ||
                        barycentrics.outsideAmount >
                            kStrictSourceBarycentricOutsideTolerance;
                    if (barycentrics.reconstructionError > acceptedPositionTolerance ||
                        barycentrics.outsideAmount >
                            kAcceptedSourceBarycentricOutsideTolerance)
                    {
                        std::ostringstream message;
                        message
                            << "Clipped vertex/source-triangle correspondence is outside "
                               "the accepted numerical tolerance: "
                            << "sourceTriangle=" << sourceTriangleIndex
                            << ", positionError=" << barycentrics.reconstructionError
                            << ", relativePositionError=" << relativePositionError
                            << ", outsideAmount=" << barycentrics.outsideAmount
                            << ", sourceTriangleScale=" << sourceScaleDouble
                            << ", acceptedPositionTolerance="
                            << acceptedPositionTolerance
                            << ", acceptedOutsideTolerance="
                            << kAcceptedSourceBarycentricOutsideTolerance;
                        throw std::runtime_error(message.str());
                    }
                    if (usesRelaxedNumericalTolerance)
                        ++relaxedCorrespondenceVertexCount;

                    GltfSkinning::LinearColor interpolated = {};
                    interpolated.r = 0.0f;
                    interpolated.g = 0.0f;
                    interpolated.b = 0.0f;
                    interpolated.a = 0.0f;
                    for (std::size_t corner = 0u; corner < 3u; ++corner)
                    {
                        const float weight = static_cast<float>(barycentrics.weight[corner]);
                        interpolated.r += sourceTriangle->colors[corner].r * weight;
                        interpolated.g += sourceTriangle->colors[corner].g * weight;
                        interpolated.b += sourceTriangle->colors[corner].b * weight;
                        interpolated.a += sourceTriangle->colors[corner].a * weight;
                    }
                    baseColor = multiplyColor(
                        interpolated,
                        sourceTriangle->baseColorFactor);
                    if (!std::isfinite(baseColor.r) || !std::isfinite(baseColor.g) ||
                        !std::isfinite(baseColor.b) || !std::isfinite(baseColor.a))
                    {
                        throw std::runtime_error(
                            "GLB-derived clipped vertex color contains a non-finite component.");
                    }
                    ++reconstructedColorVertexCount;

                    if (sourceTriangle->normalTextureIndex >= 0)
                    {
                        texcoord = objectMesh.texcoords[localIndex];
                        tangent = objectMesh.tangents[localIndex].xyz;
                        tangent = tangent - normal * SampleMath::dot(normal, tangent);
                        tangent = SampleMath::normalize(tangent);
                        if (SampleMath::dot(tangent, tangent) <= 1.0e-20f)
                        {
                            if (gpuNormalTriangle.tangentHandedness != 0.0f)
                            {
                                throw std::runtime_error(
                                    "A conforming normal-mapped clipped tangent is degenerate after orthogonalization.");
                            }
                            const Vec3 helper = std::fabs(normal.y) < 0.9f
                                ? Vec3{ 0.0f, 1.0f, 0.0f }
                                : Vec3{ 1.0f, 0.0f, 0.0f };
                            tangent = SampleMath::normalize(
                                SampleMath::cross(helper, normal));
                        }
                    }
                }

                TetRasterVertex vertex = {};
                vertex.restLocalPosition = localMesh.vertices[localIndex];
                vertex.restNormal = normal;
                vertex.restTangent = tangent;
                vertex.texcoord = DirectX::XMFLOAT2(texcoord.u, texcoord.v);
                vertex.colorRgba8 = packLinearColorRgba8(baseColor);
                vertex.instanceIndex = static_cast<uint32_t>(instanceIndex);
                const uint32_t globalIndex = static_cast<uint32_t>(vertices.size());
                vertices.push_back(vertex);
                // Tangent interpolation is needed only for a normal-mapped source triangle.
                sourceNormalBinding.skinTangent = sourceTriangle && sourceTriangle->normalTextureIndex >= 0 ? 1u : 0u;
                if (hasSkinnedNormalSource())
                {
                    // Canonical source function: ignore zero-weight corners and
                    // sort active indices. The zero terms keep a valid mapped
                    // source vertex, so an unused/uninitialized tangent is never read.
                    std::array<std::pair<uint32_t,float>,3> active{};
                    std::size_t count=0;
                    for(std::size_t c=0;c<3;++c)
                        if(sourceNormalBinding.barycentric[c]>0)
                            active[count++]={sourceNormalBinding.sourceVertices[c],sourceNormalBinding.barycentric[c]};
                    std::sort(active.begin(),active.begin()+static_cast<std::ptrdiff_t>(count));
                    if(count==0)throw std::runtime_error("Empty source normal correspondence.");
                    for(std::size_t c=0;c<3;++c)
                    {
                        sourceNormalBinding.sourceVertices[c]=c<count?active[c].first:active[0].first;
                        sourceNormalBinding.barycentric[c]=c<count?active[c].second:0.0f;
                    }
                    sourceNormalBindings.push_back(sourceNormalBinding);
                }
                vertexRemap.emplace(key, globalIndex);
                indices.push_back(globalIndex);
            }
            normalTriangles.push_back(gpuNormalTriangle);
        }
    }

    // Source IDs alone are not shading seams. Share only byte-identical raster
    // attributes AND the same source-normal function; preserve all true seams.
    namespace reuse=TetCageAPI::vertex_reuse;
    const std::size_t unsharedRasterVertices=vertices.size();
    const auto hash=[&](std::size_t i)
    {
        uint64_t h=UINT64_C(14695981039346656037);
        const auto bytes=[&](const void* data,std::size_t size)
        {
            for(std::size_t b=0;b<size;b+=sizeof(uint32_t))
            {
                uint32_t word=0;std::memcpy(&word,static_cast<const uint8_t*>(data)+b,sizeof(word));
                reuse::hashExactWord(h,word);
            }
        };
        bytes(&vertices[i],sizeof(TetRasterVertex));
        if(hasSkinnedNormalSource())bytes(&sourceNormalBindings[i],sizeof(TetSourceNormalBinding));
        return h;
    };
    const auto equal=[&](std::size_t a,std::size_t b)
    {
        return std::memcmp(&vertices[a],&vertices[b],sizeof(TetRasterVertex))==0 &&
            (!hasSkinnedNormalSource() || std::memcmp(&sourceNormalBindings[a],&sourceNormalBindings[b],sizeof(TetSourceNormalBinding))==0);
    };
    const auto remap=reuse::makeExactVertexRemap(vertices.size(),hash,equal);
    for(uint32_t& index:indices)index=static_cast<uint32_t>(remap.oldToNew.at(index));
    reuse::compactExactVertexTuples(vertices,remap.first);
    if(hasSkinnedNormalSource())reuse::compactExactVertexTuples(sourceNormalBindings,remap.first);
    std::cout << "Exact raster reuse: before=" << unsharedRasterVertices << ", after=" << vertices.size()
              << ", attributes/source functions/owning tets preserved\n";

    if (vertices.empty() || indices.empty())
        throw std::runtime_error("No consolidated tet raster geometry was produced.");
    if ((indices.size() % 3u) != 0u)
        throw std::runtime_error("Consolidated tet raster index count is not divisible by three.");
    if (normalTriangles.size() != indices.size() / 3u)
        throw std::runtime_error("Tet normal-material metadata is not aligned with raster primitives.");

    if (sourceTextureTriangleCount != 0u)
    {
        std::ostringstream message;
        message
            << "The clipped surface references " << sourceTextureTriangleCount
            << " triangles whose GLB material uses baseColorTexture. The benchmark reconstructs "
               "COLOR_0 * baseColorFactor but does not yet reconstruct texture UV sampling.";
        throw std::runtime_error(message.str());
    }

    const uint64_t vertexBytes =
        static_cast<uint64_t>(sizeof(TetRasterVertex)) * vertices.size();
    const uint64_t indexBytes =
        static_cast<uint64_t>(sizeof(uint32_t)) * indices.size();
    const uint64_t normalTriangleBytes =
        static_cast<uint64_t>(sizeof(GpuNormalTriangle)) * normalTriangles.size();
    if (vertexBytes > std::numeric_limits<UINT>::max() ||
        indexBytes > std::numeric_limits<UINT>::max())
    {
        throw std::runtime_error(
            "Consolidated raster buffers exceed D3D12 VBV/IBV UINT size limits.");
    }

    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset allocator for GPU-local tet raster geometry");
    throwIfFailed(
        m_commandList->Reset(
            m_commandAllocators[m_frameIndex].Get(),
            nullptr),
        "Reset command list for GPU-local tet raster geometry");
    std::vector<GpuBuffer> uploadStagingBuffers;
    uploadStagingBuffers.reserve(hasSkinnedNormalSource() ? 4u : 3u);
    if (hasSkinnedNormalSource())
    {
        if (sourceNormalBindings.size() != vertices.size())
            throw std::runtime_error("Skinned tet normal bindings are incomplete.");
        m_tetSourceNormalBindings = createDefaultBufferWithDataRecorded(
            sourceNormalBindings.data(), sizeof(TetSourceNormalBinding) * sourceNormalBindings.size(),
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE, uploadStagingBuffers);
    }
    m_tetRasterVertexBuffer = createDefaultBufferWithDataRecorded(
        vertices.data(),
        vertexBytes,
        D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER,
        uploadStagingBuffers);
    m_tetRasterIndexBuffer = createDefaultBufferWithDataRecorded(
        indices.data(),
        indexBytes,
        D3D12_RESOURCE_STATE_INDEX_BUFFER,
        uploadStagingBuffers);
    m_tetNormalTriangles = createDefaultBufferWithDataRecorded(
        normalTriangles.data(),
        normalTriangleBytes,
        D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    reportStartupProgress(0.69f, "Uploading consolidated tet raster geometry");
    executeInitializationCommandsAndWait(
        "Close GPU-local tet raster geometry upload command list");

    m_tetRasterVertexBufferView.BufferLocation =
        m_tetRasterVertexBuffer.resource->GetGPUVirtualAddress();
    m_tetRasterVertexBufferView.SizeInBytes = static_cast<UINT>(vertexBytes);
    m_tetRasterVertexBufferView.StrideInBytes = sizeof(TetRasterVertex);
    m_tetRasterIndexBufferView.BufferLocation =
        m_tetRasterIndexBuffer.resource->GetGPUVirtualAddress();
    m_tetRasterIndexBufferView.SizeInBytes = static_cast<UINT>(indexBytes);
    m_tetRasterIndexBufferView.Format = DXGI_FORMAT_R32_UINT;
    m_tetRasterVertexCount = static_cast<uint32_t>(vertices.size());
    m_tetRasterIndexCount = static_cast<uint32_t>(indices.size());
    m_tetRasterGeometryBytes = vertexBytes + indexBytes + normalTriangleBytes
        + sizeof(TetSourceNormalBinding) * sourceNormalBindings.size();

    std::cout
        << "Consolidated tet raster mesh: vertices=" << m_tetRasterVertexCount
        << ", indices=" << m_tetRasterIndexCount
        << ", triangles=" << (m_tetRasterIndexCount / 3u)
        << ", GPU-local bytes=" << m_tetRasterGeometryBytes
        << ", GLB-color vertices=" << reconstructedColorVertexCount
        << ", normal-mapped triangles=" << normalMappedTriangleCount
        << ", mixed-sign compatibility triangles=" << mixedTangentTriangleCount
        << ", max source-position error=" << maximumReconstructionError
        << ", max relative source-position error="
        << maximumRelativeReconstructionError
        << ", max barycentric outside amount=" << maximumOutsideAmount
        << ", relaxed numerical correspondences="
        << relaxedCorrespondenceVertexCount
        << "\n";
    if (relaxedCorrespondenceVertexCount != 0u)
    {
        std::cout
            << "Warning: accepted " << relaxedCorrespondenceVertexCount
            << " clipped vertex/source-triangle correspondences that exceeded "
               "the strict diagnostic threshold but remained within the relaxed "
               "float-clipping tolerance. Colors use clamped, renormalized "
               "source-triangle barycentrics.\n";
    }
}

void DxrRenderer::createGroundGeometry()
{
    if (!(m_groundHalfExtent > 0.0f) || !std::isfinite(m_groundHalfExtent) ||
        !std::isfinite(m_groundY))
    {
        throw std::runtime_error("Ground geometry parameters are invalid.");
    }

    const float minX = m_groundCenter.x - m_groundHalfExtent;
    const float maxX = m_groundCenter.x + m_groundHalfExtent;
    const float minZ = m_groundCenter.z - m_groundHalfExtent;
    const float maxZ = m_groundCenter.z + m_groundHalfExtent;
    const uint32_t groundColor = packLinearColorRgba8(
        GltfSkinning::LinearColor{ 0.24f, 0.28f, 0.20f, 1.0f });

    std::array<TetRasterVertex, 4> vertices = {};
    const std::array<Vec3, 4> groundPositions = {
        Vec3{ minX, m_groundY, minZ },
        Vec3{ minX, m_groundY, maxZ },
        Vec3{ maxX, m_groundY, maxZ },
        Vec3{ maxX, m_groundY, minZ }
    };
    for (std::size_t index = 0u; index < vertices.size(); ++index)
    {
        vertices[index].restLocalPosition = groundPositions[index];
        vertices[index].restNormal = { 0.0f, 1.0f, 0.0f };
        vertices[index].restTangent = { 1.0f, 0.0f, 0.0f };
        vertices[index].texcoord = DirectX::XMFLOAT2(0.0f, 0.0f);
        vertices[index].colorRgba8 = groundColor;
        vertices[index].instanceIndex = 0u;
    }
    const std::array<uint32_t, 6> indices = { 0u, 1u, 2u, 0u, 2u, 3u };

    const uint64_t vertexBytes = sizeof(vertices);
    const uint64_t indexBytes = sizeof(indices);
    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset allocator for GPU-local ground geometry");
    throwIfFailed(
        m_commandList->Reset(
            m_commandAllocators[m_frameIndex].Get(),
            nullptr),
        "Reset command list for GPU-local ground geometry");
    std::vector<GpuBuffer> uploadStagingBuffers;
    uploadStagingBuffers.reserve(2u);
    m_groundVertexBuffer = createDefaultBufferWithDataRecorded(
        vertices.data(),
        vertexBytes,
        D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER,
        uploadStagingBuffers);
    m_groundIndexBuffer = createDefaultBufferWithDataRecorded(
        indices.data(),
        indexBytes,
        D3D12_RESOURCE_STATE_INDEX_BUFFER,
        uploadStagingBuffers);
    executeInitializationCommandsAndWait(
        "Close GPU-local ground geometry upload command list");

    m_groundVertexBufferView.BufferLocation =
        m_groundVertexBuffer.resource->GetGPUVirtualAddress();
    m_groundVertexBufferView.SizeInBytes = static_cast<UINT>(vertexBytes);
    m_groundVertexBufferView.StrideInBytes = sizeof(TetRasterVertex);
    m_groundIndexBufferView.BufferLocation =
        m_groundIndexBuffer.resource->GetGPUVirtualAddress();
    m_groundIndexBufferView.SizeInBytes = static_cast<UINT>(indexBytes);
    m_groundIndexBufferView.Format = DXGI_FORMAT_R32_UINT;
    m_groundIndexCount = static_cast<uint32_t>(indices.size());
    m_groundGeometryBytes = vertexBytes + indexBytes;
}

void DxrRenderer::createDefaultRaytracingBoneBuffer()
{
    m_gpuBoneCount = 1u;
    GpuBoneMatrix identity;
    identity.c0 = DirectX::XMFLOAT4(1.0f, 0.0f, 0.0f, 0.0f);
    identity.c1 = DirectX::XMFLOAT4(0.0f, 1.0f, 0.0f, 0.0f);
    identity.c2 = DirectX::XMFLOAT4(0.0f, 0.0f, 1.0f, 0.0f);
    identity.c3 = DirectX::XMFLOAT4(0.0f, 0.0f, 0.0f, 1.0f);

    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset allocator for default ray-tracing bone buffers");
    throwIfFailed(
        m_commandList->Reset(
            m_commandAllocators[m_frameIndex].Get(),
            nullptr),
        "Reset command list for default ray-tracing bone buffers");
    std::vector<GpuBuffer> uploadStagingBuffers;
    uploadStagingBuffers.reserve(2u);
    m_gpuBoneMatrices = createDefaultBufferWithDataRecorded(
        &identity,
        sizeof(identity),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_gpuPrevBoneMatrices = createDefaultBufferWithDataRecorded(
        &identity,
        sizeof(identity),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
    m_gpuBoneMatricesState =
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    m_gpuPrevBoneMatricesState =
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
    executeInitializationCommandsAndWait(
        "Close default ray-tracing bone-buffer upload command list");
}

void DxrRenderer::createTetDataBuffer(
    std::vector<GpuBuffer>& uploadStagingBuffers)
{
    if (m_scene.tets.empty())
    {
        throw std::runtime_error(
            "Cannot create ray-tracing tet data for an empty cage.");
    }

    std::vector<GpuTetData> tets(m_scene.tets.size());
    for (std::size_t tetIndex = 0;
         tetIndex < m_scene.tets.size();
         ++tetIndex)
    {
        const Tet& tet = m_scene.tets[tetIndex];
        std::array<Vec3, 4> restTet;
        for (int corner = 0; corner < 4; ++corner)
        {
            restTet[corner] = m_scene.restVertices[
                static_cast<std::size_t>(tet.v[corner])];
        }

        const SampleMath::Mat3 restBasis = SampleMath::makeBasisColumns(
            restTet[1] - restTet[0],
            restTet[2] - restTet[0],
            restTet[3] - restTet[0]);
        const float restDeterminant = SampleMath::determinant(restBasis);
        const SampleMath::Mat3 inverseRest = SampleMath::inverse(restBasis);

        GpuTetData gpuTet;
        gpuTet.vertexIndex = DirectX::XMUINT4(
            static_cast<uint32_t>(tet.v[0]),
            static_cast<uint32_t>(tet.v[1]),
            static_cast<uint32_t>(tet.v[2]),
            static_cast<uint32_t>(tet.v[3]));
        gpuTet.invRestRow0 = DirectX::XMFLOAT4(
            inverseRest.m[0][0],
            inverseRest.m[0][1],
            inverseRest.m[0][2],
            restDeterminant);
        gpuTet.invRestRow1 = DirectX::XMFLOAT4(
            inverseRest.m[1][0],
            inverseRest.m[1][1],
            inverseRest.m[1][2],
            0.0f);
        gpuTet.invRestRow2 = DirectX::XMFLOAT4(
            inverseRest.m[2][0],
            inverseRest.m[2][1],
            inverseRest.m[2][2],
            0.0f);
        tets[tetIndex] = gpuTet;
    }

    m_gpuTets = createDefaultBufferWithDataRecorded(
        tets.data(),
        sizeof(GpuTetData) * tets.size(),
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
        uploadStagingBuffers);
}

void DxrRenderer::createDefaultCageMotionResources()
{
    // The CPU cage-keyframe/rest path mirrors the skeletal copy-major layout so
    // raster descriptor indexing is identical for every animation source. CPU
    // writes land in staging buffers; all renderer-visible payloads stay in
    // DEFAULT heaps.
    throwIfFailed(
        m_commandAllocators[m_frameIndex]->Reset(),
        "Reset allocator for CPU cage GPU-local resources");
    throwIfFailed(
        m_commandList->Reset(
            m_commandAllocators[m_frameIndex].Get(),
            nullptr),
        "Reset command list for CPU cage GPU-local resources");
    std::vector<GpuBuffer> uploadStagingBuffers;
    createTetDataBuffer(uploadStagingBuffers);
    executeInitializationCommandsAndWait(
        "Close CPU cage static-data upload command list");

    const uint64_t cageVertexBytes = sizeof(Vec3) *
        static_cast<uint64_t>(std::max(
            1u,
            m_totalAnimatedCageVertexCount));
    m_gpuSkinnedVertices = createBuffer(
        cageVertexBytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuPrevSkinnedVertices = createBuffer(
        cageVertexBytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_gpuSkinnedVertexState = D3D12_RESOURCE_STATE_COPY_DEST;
    m_gpuPrevSkinnedVertexState = D3D12_RESOURCE_STATE_COPY_DEST;

    const uint64_t instanceDescBytes =
        sizeof(D3D12_RAYTRACING_INSTANCE_DESC) *
        static_cast<uint64_t>(std::max(1u, m_totalTetInstanceCount));
    m_cpuInstanceDescs = createBuffer(
        instanceDescBytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_cpuInstanceDescState = D3D12_RESOURCE_STATE_COPY_DEST;
    const uint64_t inverseTransposeBytes =
        sizeof(GpuInverseTranspose3x3) *
        static_cast<uint64_t>(std::max(1u, m_totalTetInstanceCount));
    m_cpuInverseTransposeMatrices = createBuffer(
        inverseTransposeBytes,
        D3D12_HEAP_TYPE_DEFAULT,
        D3D12_RESOURCE_STATE_COPY_DEST);
    m_cpuInverseTransposeState = D3D12_RESOURCE_STATE_COPY_DEST;

    for (uint32_t frame = 0; frame < FrameCount; ++frame)
    {
        m_cpuSkinnedVerticesUpload[frame] = createBuffer(
            cageVertexBytes,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
        m_cpuPrevSkinnedVerticesUpload[frame] = createBuffer(
            cageVertexBytes,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
        m_cpuInstanceDescUpload[frame] = createBuffer(
            instanceDescBytes,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
        m_cpuInverseTransposeUpload[frame] = createBuffer(
            inverseTransposeBytes,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ);
    }

    m_cpuPreviousCageVertices.assign(
        std::max(1u, m_totalAnimatedCageVertexCount),
        Vec3{});
}

void DxrRenderer::buildOrUpdateTlasCpuFallback(
    float playbackTime,
    float previousPlaybackTime)
{
    if (!m_gpuSkinnedVertices.resource || !m_gpuPrevSkinnedVertices.resource)
        throw std::runtime_error("CPU cage-motion buffers were not created.");
    if (m_copyTranslations.size() != m_copyCount)
        throw std::runtime_error("Copy layout was not initialized before CPU cage playback.");

    const uint32_t perCopyVertexCount =
        static_cast<uint32_t>(m_scene.restVertices.size());
    std::vector<Vec3> currentVertices(m_totalAnimatedCageVertexCount);
    std::vector<Vec3> previousVertices(m_totalAnimatedCageVertexCount);

    for (uint32_t copyIndex = 0; copyIndex < m_copyCount; ++copyIndex)
    {
        std::vector<Vec3> currentCopy = sampleCageVertices(
            m_scene,
            copyPlaybackTime(copyIndex, playbackTime));
        std::vector<Vec3> previousCopy = sampleCageVertices(
            m_scene,
            copyPlaybackTime(copyIndex, previousPlaybackTime));
        if (currentCopy.size() != m_scene.restVertices.size() ||
            previousCopy.size() != m_scene.restVertices.size())
        {
            throw std::runtime_error("Animated cage vertex count mismatch.");
        }

        const uint32_t vertexBase = copyIndex * perCopyVertexCount;
        const Vec3 translation = m_copyTranslations[copyIndex];
        for (uint32_t vertexIndex = 0; vertexIndex < perCopyVertexCount; ++vertexIndex)
        {
            currentVertices[vertexBase + vertexIndex] =
                currentCopy[vertexIndex] + translation;
            previousVertices[vertexBase + vertexIndex] =
                previousCopy[vertexIndex] + translation;
        }
    }

    const uint64_t cageVertexBytes =
        sizeof(Vec3) * currentVertices.size();
    writeUploadBuffer(
        m_cpuSkinnedVerticesUpload[m_frameIndex],
        currentVertices.data(),
        cageVertexBytes,
        "Map current copy-major CPU cage staging buffer");
    writeUploadBuffer(
        m_cpuPrevSkinnedVerticesUpload[m_frameIndex],
        previousVertices.data(),
        cageVertexBytes,
        "Map previous copy-major CPU cage staging buffer");
    recordUploadToDefault(
        m_gpuSkinnedVertices,
        m_gpuSkinnedVertexState,
        m_cpuSkinnedVerticesUpload[m_frameIndex],
        cageVertexBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    recordUploadToDefault(
        m_gpuPrevSkinnedVertices,
        m_gpuPrevSkinnedVertexState,
        m_cpuPrevSkinnedVerticesUpload[m_frameIndex],
        cageVertexBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    recordGpuTimestamp(GpuTimestampPoint::AnimationUploadsEnd);
    // CPU cage-keyframe playback performs no GPU cage-skinning dispatch. Keep
    // the ordered boundary complete so this stage reports approximately zero.
    recordGpuTimestamp(GpuTimestampPoint::CageSkinEnd);

    std::vector<D3D12_RAYTRACING_INSTANCE_DESC> instances(
        m_totalTetInstanceCount);
    std::vector<GpuInverseTranspose3x3> inverseTransposeMatrices(
        m_totalTetInstanceCount);
    const uint32_t compactTetCount = static_cast<uint32_t>(m_blases.size());
    for (uint32_t copyIndex = 0; copyIndex < m_copyCount; ++copyIndex)
    {
        const uint32_t vertexBase = copyIndex * perCopyVertexCount;
        const uint32_t descriptorBase = copyIndex * compactTetCount;
        for (uint32_t compactIndex = 0; compactIndex < compactTetCount; ++compactIndex)
        {
            const uint32_t descriptorIndex = descriptorBase + compactIndex;
            const uint32_t tetIndex = m_blasTetIndices[compactIndex];
            const Tet& tet = m_scene.tets[tetIndex];
            std::array<Vec3, 4> restTet;
            std::array<Vec3, 4> animTet;
            for (int k = 0; k < 4; ++k)
            {
                const uint32_t cageVertexIndex =
                    static_cast<uint32_t>(tet.v[static_cast<std::size_t>(k)]);
                restTet[static_cast<std::size_t>(k)] =
                    m_scene.restVertices[cageVertexIndex];
                animTet[static_cast<std::size_t>(k)] =
                    currentVertices[vertexBase + cageVertexIndex];
            }

            const SampleMath::Mat3 restBasis = SampleMath::makeBasisColumns(
                restTet[1] - restTet[0],
                restTet[2] - restTet[0],
                restTet[3] - restTet[0]);
            const SampleMath::Mat3 animatedBasis = SampleMath::makeBasisColumns(
                animTet[1] - animTet[0],
                animTet[2] - animTet[0],
                animTet[3] - animTet[0]);
            const float relativeTetThreshold = std::max(
                std::fabs(SampleMath::determinant(restBasis)) * 1.0e-10f,
                1.0e-30f);
            const bool animatedTetIsUsable =
                std::fabs(SampleMath::determinant(animatedBasis)) >
                relativeTetThreshold;
            const Affine3x4 transform = animatedTetIsUsable
                ? SampleMath::makeTetInstanceTransform(restTet, animTet)
                : SampleMath::makeTetInstanceTransform(restTet, restTet);

            D3D12_RAYTRACING_INSTANCE_DESC desc = {};
            for (int r = 0; r < 3; ++r)
            {
                for (int c = 0; c < 4; ++c)
                    desc.Transform[r][c] = transform.m[r][c];
            }
            desc.InstanceID = descriptorIndex;
            desc.InstanceMask = animatedTetIsUsable ? 0xFF : 0x00;
            desc.InstanceContributionToHitGroupIndex = 0;
            desc.Flags = D3D12_RAYTRACING_INSTANCE_FLAG_NONE;
            desc.AccelerationStructure =
                m_blases[compactIndex].result.resource->GetGPUVirtualAddress();
            instances[descriptorIndex] = desc;
            inverseTransposeMatrices[descriptorIndex] =
                makeGpuInverseTransposeMatrix(transform, animatedTetIsUsable);
        }
    }

    // CPU cage-keyframe path. The glTF/GLB skeletal path writes the same
    // copy-major descriptor layout on the GPU. The TLAS and raster vertex
    // shader both consume the GPU-local DEFAULT-heap destination.
    const uint64_t instanceDescBytes =
        sizeof(D3D12_RAYTRACING_INSTANCE_DESC) * instances.size();
    writeUploadBuffer(
        m_cpuInstanceDescUpload[m_frameIndex],
        instances.data(),
        instanceDescBytes,
        "Map CPU instance-descriptor staging buffer");
    recordUploadToDefault(
        m_cpuInstanceDescs,
        m_cpuInstanceDescState,
        m_cpuInstanceDescUpload[m_frameIndex],
        instanceDescBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    const uint64_t inverseTransposeBytes =
        sizeof(GpuInverseTranspose3x3) * inverseTransposeMatrices.size();
    writeUploadBuffer(
        m_cpuInverseTransposeUpload[m_frameIndex],
        inverseTransposeMatrices.data(),
        inverseTransposeBytes,
        "Map CPU inverse-transpose staging buffer");
    recordUploadToDefault(
        m_cpuInverseTransposeMatrices,
        m_cpuInverseTransposeState,
        m_cpuInverseTransposeUpload[m_frameIndex],
        inverseTransposeBytes,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
    recordGpuTimestamp(GpuTimestampPoint::AffineDescriptorsEnd);
    recordGpuTimestamp(GpuTimestampPoint::DynamicTetEnd);
    recordGpuTimestamp(GpuTimestampPoint::AsInputsReadyEnd);

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_INPUTS inputs = {};
    inputs.Type = D3D12_RAYTRACING_ACCELERATION_STRUCTURE_TYPE_TOP_LEVEL;
    inputs.DescsLayout = D3D12_ELEMENTS_LAYOUT_ARRAY;
    inputs.InstanceDescs =
        m_cpuInstanceDescs.resource->GetGPUVirtualAddress();
    inputs.NumDescs = m_totalTetInstanceCount;
    inputs.Flags =
        D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BUILD_FLAG_PREFER_FAST_TRACE;

    D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO info = {};
    m_device->GetRaytracingAccelerationStructurePrebuildInfo(&inputs, &info);
    validateAccelerationPrebuildInfo(info, "CPU-fallback multi-copy TLAS");
    const uint64_t tlasResultBytes = alignTo(
        info.ResultDataMaxSizeInBytes,
        D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT);
    const uint64_t tlasScratchBytes = requiredInitialBuildScratchBytes(info);
    if (!m_tlasResult.resource || m_tlasResult.size < tlasResultBytes)
    {
        m_tlasResult = createBuffer(
            tlasResultBytes,
            D3D12_HEAP_TYPE_DEFAULT,
            D3D12_RESOURCE_STATE_RAYTRACING_ACCELERATION_STRUCTURE,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    }
    if (!m_tlasScratch.resource || m_tlasScratch.size < tlasScratchBytes)
    {
        m_tlasScratch = createBuffer(
            tlasScratchBytes,
            D3D12_HEAP_TYPE_DEFAULT,
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
            D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS);
    }

    D3D12_BUILD_RAYTRACING_ACCELERATION_STRUCTURE_DESC build = {};
    build.Inputs = inputs;
    build.DestAccelerationStructureData =
        m_tlasResult.resource->GetGPUVirtualAddress();
    build.ScratchAccelerationStructureData =
        m_tlasScratch.resource->GetGPUVirtualAddress();

    m_commandList->BuildRaytracingAccelerationStructure(&build, 0, nullptr);
    D3D12_RESOURCE_BARRIER barrier = uavBarrier(m_tlasResult.resource.Get());
    m_commandList->ResourceBarrier(1, &barrier);
    recordGpuTimestamp(GpuTimestampPoint::TlasEnd);

    // Audit the CPU-authored tet path after its first TLAS allocation.
    if (!m_tetGpuLocalAuditCompleted)
    {
        validateGpuLocalResourcePolicy();
        m_tetGpuLocalAuditCompleted = true;
    }

    m_cpuPreviousCageVertices = std::move(currentVertices);
}

float DxrRenderer::animationDurationSeconds() const
{
    if (m_scene.hasSkeletalPlayback())
        return std::max(0.0f, m_scene.skinningAsset.durationSeconds());
    if (m_scene.cageAnimation.framesPerSecond > 0.0f &&
        m_scene.cageAnimation.frames.size() > 1u)
    {
        return static_cast<float>(m_scene.cageAnimation.frames.size()) /
            m_scene.cageAnimation.framesPerSecond;
    }
    return 0.0f;
}

float DxrRenderer::copyPlaybackTime(uint32_t copyIndex, float basePlaybackTime) const
{
    if (copyIndex >= m_copyPhaseOffsetsSeconds.size())
        return basePlaybackTime;
    return basePlaybackTime + m_copyPhaseOffsetsSeconds[copyIndex];
}

void DxrRenderer::initializeCopyLayout(
    const Vec3& objectBoundsMin,
    const Vec3& objectBoundsMax)
{
    const float extentX = std::max(0.0f, objectBoundsMax.x - objectBoundsMin.x);
    const float extentZ = std::max(0.0f, objectBoundsMax.z - objectBoundsMin.z);
    const Vec3 objectCenter = (objectBoundsMin + objectBoundsMax) * 0.5f;
    const Bounds3 objectBounds{ objectBoundsMin, objectBoundsMax, true };
    const float objectRadius = boundsRadiusAround(objectBounds, objectCenter);

    if (m_config.instanceSpacing > 0.0f)
    {
        m_resolvedInstanceSpacing = m_config.instanceSpacing;
    }
    else
    {
        const float horizontalExtent = std::max(extentX, extentZ);
        const float fallbackExtent = std::max(0.1f, objectRadius * 0.5f);
        m_resolvedInstanceSpacing =
            std::max(horizontalExtent > 1.0e-6f ? horizontalExtent * 1.35f : fallbackExtent,
                     1.0e-3f);
    }

    m_copyTranslations.resize(m_copyCount);
    const float gridCenterX = 0.5f * static_cast<float>(m_gridColumns - 1u);
    const float gridCenterZ = 0.5f * static_cast<float>(m_gridRows - 1u);
    for (uint32_t copyIndex = 0; copyIndex < m_copyCount; ++copyIndex)
    {
        const uint32_t column = copyIndex % m_gridColumns;
        const uint32_t row = copyIndex / m_gridColumns;
        m_copyTranslations[copyIndex] = {
            (static_cast<float>(column) - gridCenterX) * m_resolvedInstanceSpacing,
            0.0f,
            (static_cast<float>(row) - gridCenterZ) * m_resolvedInstanceSpacing
        };
    }

    const float duration = animationDurationSeconds();
    m_copyPhaseOffsetsSeconds.assign(m_copyCount, 0.0f);
    if (m_config.independentAnimationPhases && duration > 0.0f)
    {
        for (uint32_t copyIndex = 1u; copyIndex < m_copyCount; ++copyIndex)
        {
            const uint32_t key = m_config.animationPhaseSeed ^
                (copyIndex * 0x9e3779b9u + 0x85ebca6bu);
            m_copyPhaseOffsetsSeconds[copyIndex] = stableUnitFloat(key) * duration;
        }
    }
}

void DxrRenderer::initializeCameraFit()
{
    Bounds3 objectBounds;

    // Build an animation-wide bound for one copy. The same bound then defines
    // automatic grid spacing and is translated into every configured grid cell.
    includePoints(objectBounds, m_scene.restVertices);
    for (const MicroMesh& mesh : m_scene.microMeshes)
        includePoints(objectBounds, mesh.vertices);

    std::size_t cameraFitAnimationSamples = 0u;
    if (m_scene.hasSkeletalPlayback() &&
        m_scene.skinningAsset.durationSeconds() > 0.0f)
    {
        const float duration = m_scene.skinningAsset.durationSeconds();
        std::vector<float> times =
            m_scene.skinningAsset.selectedAnimationSampleTimes();
        constexpr int UniformAnimationBoundsSamples = 64;
        times.reserve(times.size() + UniformAnimationBoundsSamples);
        for (int i = 0; i < UniformAnimationBoundsSamples; ++i)
        {
            const float u = UniformAnimationBoundsSamples > 1
                ? static_cast<float>(i) /
                    static_cast<float>(UniformAnimationBoundsSamples - 1)
                : 0.0f;
            times.push_back(u * duration);
        }
        std::sort(times.begin(), times.end());
        times.erase(
            std::unique(
                times.begin(),
                times.end(),
                [](float a, float b) { return std::abs(a - b) <= 1.0e-5f; }),
            times.end());
        for (float time : times)
        {
            includePoints(objectBounds, sampleCageVertices(m_scene, time));
            ++cameraFitAnimationSamples;
        }
    }
    else if (!m_scene.cageAnimation.frames.empty())
    {
        for (const std::vector<Vec3>& frame : m_scene.cageAnimation.frames)
        {
            includePoints(objectBounds, frame);
            ++cameraFitAnimationSamples;
        }
    }

    if (!objectBounds.valid)
    {
        objectBounds.minp = { -0.5f, -0.5f, -0.5f };
        objectBounds.maxp = {  0.5f,  0.5f,  0.5f };
        objectBounds.valid = true;
    }

    initializeCopyLayout(objectBounds.minp, objectBounds.maxp);

    // Keep the animation-wide lower Y of every copy on the receiver plane. With
    // automatic ground placement no translation is needed: the plane is placed
    // exactly at the translated scene minimum. An explicit --ground-y moves all
    // copies by the same Y offset so their lower bound still touches that plane.
    if (m_config.groundYOverride)
    {
        const float yOffset = m_config.groundY - objectBounds.minp.y;
        for (Vec3& translation : m_copyTranslations)
            translation.y = yOffset;
    }

    Bounds3 sceneBounds;
    for (const Vec3& translation : m_copyTranslations)
    {
        includePoint(sceneBounds, objectBounds.minp + translation);
        includePoint(sceneBounds, objectBounds.maxp + translation);
    }
    if (!sceneBounds.valid)
        throw std::runtime_error("Could not determine animation-grid bounds.");

    m_sceneBoundsMin = sceneBounds.minp;
    m_sceneBoundsMax = sceneBounds.maxp;
    const Vec3 sceneExtent = sceneBounds.maxp - sceneBounds.minp;
    const float sceneScale = std::max({
        sceneExtent.x,
        sceneExtent.y,
        sceneExtent.z,
        0.1f });

    Vec3 directionToLight = {
        m_config.lightDirectionX,
        m_config.lightDirectionY,
        m_config.lightDirectionZ
    };
    const float lightLength = SampleMath::length(directionToLight);
    if (!(lightLength > 1.0e-8f) || !std::isfinite(lightLength))
        throw std::runtime_error("The configured direction-to-light vector is invalid.");
    directionToLight = directionToLight / lightLength;
    if (directionToLight.y <= 1.0e-4f)
    {
        std::cout
            << "Warning: direction-to-light Y is non-positive; a horizontal ground "
               "plane may not receive useful directional shadows.\n";
    }

    m_groundCenter = {
        0.5f * (sceneBounds.minp.x + sceneBounds.maxp.x),
        0.0f,
        0.5f * (sceneBounds.minp.z + sceneBounds.maxp.z)
    };
    m_groundY = m_config.groundYOverride
        ? m_config.groundY
        : sceneBounds.minp.y;
    m_groundCenter.y = m_groundY;

    const float horizontalLightLength = std::sqrt(
        directionToLight.x * directionToLight.x +
        directionToLight.z * directionToLight.z);
    const float upwardLight = std::max(directionToLight.y, 0.10f);
    const float projectedShadowReach =
        std::max(sceneExtent.y, sceneScale * 0.10f) *
        horizontalLightLength / upwardLight;
    const float objectHalfExtent = 0.5f * std::max(sceneExtent.x, sceneExtent.z);
    const float automaticGroundHalfExtent =
        objectHalfExtent + projectedShadowReach + sceneScale * 0.20f;
    m_groundHalfExtent = m_config.groundSize > 0.0f
        ? 0.5f * m_config.groundSize
        : std::max(automaticGroundHalfExtent, sceneScale);
    m_shadowBias = m_config.shadowBias > 0.0f
        ? m_config.shadowBias
        : std::max(sceneScale * 2.0e-5f, 1.0e-6f);
    m_shadowRayMaxDistance = std::max(
        sceneScale * 8.0f,
        2.0f * m_groundHalfExtent + sceneExtent.y + 1.0f);

    // Fit the initial camera to both the animated objects and the generated
    // receiver so the default view immediately demonstrates the hard shadows.
    Bounds3 cameraBounds = sceneBounds;
    includePoint(cameraBounds, {
        m_groundCenter.x - m_groundHalfExtent,
        m_groundY,
        m_groundCenter.z - m_groundHalfExtent });
    includePoint(cameraBounds, {
        m_groundCenter.x + m_groundHalfExtent,
        m_groundY,
        m_groundCenter.z + m_groundHalfExtent });

    m_cameraTarget = boundsCenter(cameraBounds);
    const float radius = boundsRadiusAround(cameraBounds, m_cameraTarget);
    const float aspect = static_cast<float>(std::max<uint32_t>(1u, m_config.width)) /
        static_cast<float>(std::max<uint32_t>(1u, m_config.height));
    const float tanY = std::tan(55.0f * 3.1415926535f / 180.0f * 0.5f);
    const float tanX = tanY * aspect;
    const float minHalfFov = std::atan(std::max(1.0e-4f, std::min(tanX, tanY)));
    const float fitDistance =
        (radius * 1.05f) / std::sin(std::max(0.01f, minHalfFov));
    const float userMinimum =
        m_config.cameraDistance > 0.0f ? m_config.cameraDistance : 0.1f;
    m_cameraOrbitDistance = std::max(userMinimum, fitDistance);

    std::cout
        << "Camera/grid/ground fit: copies=" << m_copyCount
        << ", grid=" << m_gridColumns << "x" << m_gridRows
        << ", spacing=" << m_resolvedInstanceSpacing
        << ", target=(" << m_cameraTarget.x << ", " << m_cameraTarget.y
        << ", " << m_cameraTarget.z << ")"
        << ", radius=" << radius
        << ", orbit distance=" << m_cameraOrbitDistance
        << ", ground Y=" << m_groundY
        << ", ground size=" << (2.0f * m_groundHalfExtent)
        << ", shadow bias=" << m_shadowBias
        << ", shadow max distance=" << m_shadowRayMaxDistance
        << ", animation samples=" << cameraFitAnimationSamples
        << ", animation duration=" << animationDurationSeconds()
        << "\n";

    initializeFreeCameraFromFit();
}

void DxrRenderer::initializeFreeCameraFromFit()
{
    sample_utilities::dxr::initializeFreeCameraFromFit(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight});
}

DirectX::XMVECTOR DxrRenderer::cameraForwardVector() const
{
    return sample_utilities::dxr::cameraForwardVector(m_cameraPitch, m_cameraYaw);
}

DirectX::XMVECTOR DxrRenderer::cameraRightVector() const
{
    return sample_utilities::dxr::cameraRightVector(m_cameraPitch, m_cameraYaw);
}

void DxrRenderer::setKeyState(WPARAM key, bool down)
{
    sample_utilities::dxr::setKeyState(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight}, key, down);
}

void DxrRenderer::beginMouseLook(int x, int y)
{
    sample_utilities::dxr::beginMouseLook(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight}, x, y);
}

void DxrRenderer::endMouseLook()
{
    sample_utilities::dxr::endMouseLook(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight});
}

void DxrRenderer::mouseMove(int x, int y)
{
    sample_utilities::dxr::mouseMove(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight}, x, y);
}

void DxrRenderer::updateFreeCamera(float dt)
{
    sample_utilities::dxr::updateFreeCamera(sample_utilities::dxr::FreeCameraView{m_cameraPosition, m_cameraTarget, m_cameraOrbitDistance, m_cameraPitch, m_cameraYaw, m_cameraMoveSpeed, m_mouseLook, m_lastMouse, m_moveForward, m_moveBackward, m_moveLeft, m_moveRight}, dt);
}

void DxrRenderer::recordGpuTimestamp(GpuTimestampPoint point)
{
    if (!m_gpuTimestampQueryHeap || !m_commandList)
        throw std::runtime_error("GPU timestamp resources are unavailable.");
    const uint32_t pointIndex = static_cast<uint32_t>(point);
    if (pointIndex >= GpuTimestampPointCount)
        throw std::out_of_range("GPU timestamp point is outside the query range.");
    const uint32_t queryIndex =
        m_frameIndex * GpuTimestampPointCount + pointIndex;
    m_commandList->EndQuery(
        m_gpuTimestampQueryHeap.Get(),
        D3D12_QUERY_TYPE_TIMESTAMP,
        queryIndex);
}

void DxrRenderer::resolveGpuTimestampsForCurrentFrame()
{
    if (!m_gpuTimestampQueryHeap || !m_gpuTimestampReadback.resource)
        throw std::runtime_error("GPU timestamp query or readback resources are missing.");
    const uint32_t firstQuery = m_frameIndex * GpuTimestampPointCount;
    const uint64_t destinationOffset =
        static_cast<uint64_t>(firstQuery) * sizeof(uint64_t);
    m_commandList->ResolveQueryData(
        m_gpuTimestampQueryHeap.Get(),
        D3D12_QUERY_TYPE_TIMESTAMP,
        firstQuery,
        GpuTimestampPointCount,
        m_gpuTimestampReadback.resource.Get(),
        destinationOffset);
    m_gpuTimestampFrameValid[m_frameIndex] = true;
}

void DxrRenderer::recomputeGpuTimingStatistics()
{
    if (m_gpuTimingHistoryCount == 0u)
    {
        m_gpuTimingAverageMs.fill(0.0);
        m_gpuTimingP95Ms.fill(0.0);
        return;
    }

    for (uint32_t stage = 0; stage < GpuTimingStageCount; ++stage)
    {
        double sum = 0.0;
        std::array<double, GpuTimingHistoryLength> sorted = {};
        for (uint32_t sample = 0; sample < m_gpuTimingHistoryCount; ++sample)
        {
            const double value = m_gpuTimingHistoryMs[stage][sample];
            sum += value;
            sorted[sample] = value;
        }
        m_gpuTimingAverageMs[stage] =
            sum / static_cast<double>(m_gpuTimingHistoryCount);
        std::sort(
            sorted.begin(),
            sorted.begin() + m_gpuTimingHistoryCount);
        const uint32_t p95Index = std::min(
            m_gpuTimingHistoryCount - 1u,
            static_cast<uint32_t>(std::ceil(
                0.95 * static_cast<double>(m_gpuTimingHistoryCount))) - 1u);
        m_gpuTimingP95Ms[stage] = sorted[p95Index];
    }
}

void DxrRenderer::collectGpuTimingResults(uint32_t completedFrameIndex)
{
    if (completedFrameIndex >= FrameCount ||
        !m_gpuTimestampFrameValid[completedFrameIndex])
    {
        return;
    }
    if (!m_gpuTimestampReadback.resource || m_gpuTimestampFrequency == 0u)
        throw std::runtime_error("GPU timestamp readback state is invalid.");

    const uint64_t firstQuery =
        static_cast<uint64_t>(completedFrameIndex) * GpuTimestampPointCount;
    const uint64_t byteOffset = firstQuery * sizeof(uint64_t);
    const uint64_t byteCount =
        static_cast<uint64_t>(GpuTimestampPointCount) * sizeof(uint64_t);
    const D3D12_RANGE readRange = {
        static_cast<SIZE_T>(byteOffset),
        static_cast<SIZE_T>(byteOffset + byteCount)
    };

    void* mapped = nullptr;
    throwIfFailed(
        m_gpuTimestampReadback.resource->Map(0, &readRange, &mapped),
        "Map GPU timestamp readback");
    std::array<uint64_t, GpuTimestampPointCount> timestamps = {};
    std::memcpy(
        timestamps.data(),
        static_cast<const uint8_t*>(mapped) + byteOffset,
        static_cast<std::size_t>(byteCount));
    const D3D12_RANGE noCpuWrites = { 0, 0 };
    m_gpuTimestampReadback.resource->Unmap(0, &noCpuWrites);
    m_gpuTimestampFrameValid[completedFrameIndex] = false;

    for (uint32_t i = 1u; i < GpuTimestampPointCount; ++i)
    {
        if (timestamps[i] < timestamps[i - 1u])
        {
            std::cerr
                << "Discarding non-monotonic GPU timestamp frame at point "
                << i << ".\n";
            return;
        }
    }

    auto millisecondsBetween = [&](GpuTimestampPoint begin, GpuTimestampPoint end)
    {
        const uint64_t beginValue =
            timestamps[static_cast<uint32_t>(begin)];
        const uint64_t endValue =
            timestamps[static_cast<uint32_t>(end)];
        const uint64_t delta = endValue - beginValue;
        return static_cast<double>(delta) * 1000.0 /
            static_cast<double>(m_gpuTimestampFrequency);
    };

    std::array<double, GpuTimingStageCount> sample = {};
    sample[static_cast<uint32_t>(GpuTimingStage::GpuFrame)] =
        millisecondsBetween(
            GpuTimestampPoint::FrameBegin,
            GpuTimestampPoint::FrameEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::AnimationUploads)] =
        millisecondsBetween(
            GpuTimestampPoint::FrameBegin,
            GpuTimestampPoint::AnimationUploadsEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::CageSkin)] =
        millisecondsBetween(
            GpuTimestampPoint::AnimationUploadsEnd,
            GpuTimestampPoint::CageSkinEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::AffineDescriptors)] =
        millisecondsBetween(
            GpuTimestampPoint::CageSkinEnd,
            GpuTimestampPoint::AffineDescriptorsEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::DynamicTet)] =
        millisecondsBetween(
            GpuTimestampPoint::AffineDescriptorsEnd,
            GpuTimestampPoint::DynamicTetEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::AsInputTransitions)] =
        millisecondsBetween(
            GpuTimestampPoint::DynamicTetEnd,
            GpuTimestampPoint::AsInputsReadyEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::TlasBuild)] =
        millisecondsBetween(
            GpuTimestampPoint::AsInputsReadyEnd,
            GpuTimestampPoint::TlasEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::FrameDataUploads)] =
        millisecondsBetween(
            GpuTimestampPoint::TlasEnd,
            GpuTimestampPoint::FrameDataUploadsEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::GroundRaster)] =
        millisecondsBetween(
            GpuTimestampPoint::FrameDataUploadsEnd,
            GpuTimestampPoint::GroundRasterEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::TetRaster)] =
        millisecondsBetween(
            GpuTimestampPoint::GroundRasterEnd,
            GpuTimestampPoint::TetRasterEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::ShadowRays)] =
        millisecondsBetween(
            GpuTimestampPoint::TetRasterEnd,
            GpuTimestampPoint::ShadowRaysEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::Hud)] =
        millisecondsBetween(
            GpuTimestampPoint::ShadowRaysEnd,
            GpuTimestampPoint::HudEnd);
    sample[static_cast<uint32_t>(GpuTimingStage::PresentCopyTransition)] =
        millisecondsBetween(
            GpuTimestampPoint::HudEnd,
            GpuTimestampPoint::FrameEnd);

    for (double value : sample)
    {
        if (!std::isfinite(value) || value < 0.0)
        {
            std::cerr << "Discarding invalid GPU timing sample.\n";
            return;
        }
    }

    m_gpuTimingLatestMs = sample;
    for (uint32_t stage = 0; stage < GpuTimingStageCount; ++stage)
    {
        m_gpuTimingHistoryMs[stage][m_gpuTimingHistoryCursor] = sample[stage];
    }
    m_gpuTimingHistoryCursor =
        (m_gpuTimingHistoryCursor + 1u) % GpuTimingHistoryLength;
    m_gpuTimingHistoryCount = std::min(
        GpuTimingHistoryLength,
        m_gpuTimingHistoryCount + 1u);
    ++m_gpuTimingValidFrameCount;
    recomputeGpuTimingStatistics();
}

void DxrRenderer::updateGpuTimingHudInstances()
{
    m_cpuGpuTimingHudInstances.clear();
    m_gpuTimingHudInstanceCount = 0u;
    if (!m_gpuTimingHudVisible)
        return;

    std::array<const char*, GpuTimingStageCount> stageLabels = {
        "GPU FRAME",
        "ANIMATION UPLOAD",
        "CAGE SKIN CS",
        "AFFINE DESC NORMAL CS",
        "DYNAMIC TET WORK",
        "AS INPUT BARRIERS",
        "TLAS BUILD",
        "FRAME DATA UPLOAD",
        "GROUND RASTER",
        "TET RASTER",
        "SHADOW RAYS",
        "TIMING HUD",
        "PRESENT COPY/TRANSITION"
    };
    if (fullMeshModeActive())
    {
        stageLabels[static_cast<uint32_t>(GpuTimingStage::CageSkin)] =
            "FULL MESH SKIN CS";
        stageLabels[static_cast<uint32_t>(GpuTimingStage::AffineDescriptors)] =
            "FULL BLAS UPDATE";
        stageLabels[static_cast<uint32_t>(GpuTimingStage::DynamicTet)] =
            "FULL MODE IDLE";
        stageLabels[static_cast<uint32_t>(GpuTimingStage::TetRaster)] =
            "FULL MESH RASTER";
    }

    if (!fullMeshModeActive() && skinnedTetNormalsEnabled())
        stageLabels[static_cast<uint32_t>(GpuTimingStage::CageSkin)] = "CAGE + SOURCE NORMAL CS";

    std::vector<std::string> lines;
    lines.reserve(GpuTimingStageCount + 15u);
    lines.emplace_back("GPU TIMING MS             LAST      AVG      P95");
    if (canSwitchTetNormals()) lines.emplace_back("N: SWITCH TET NORMALS - AFFINE / SOURCE SKINNED");
    lines.emplace_back(fullMeshModeActive()
        ? "MODE FULL-SKINNED MESH + PER-OBJECT UPDATEABLE BLAS"
        : skinnedTetNormalsEnabled()
            ? "MODE TET + SOURCE NORMAL INTERPOLATION"
            : "MODE TET-ANIMATED RASTER + SHARED STATIC MINI-BLAS");
    {
        std::ostringstream context;
        context << "COPIES " << m_copyCount;
        if (fullMeshModeActive())
        {
            context << "   FULL BLASES " << m_fullMeshBlases.size()
                    << "   TLAS INSTANCES " << m_copyCount;
        }
        else
        {
            context << "   TETS PER COPY " << m_blases.size()
                    << "   TLAS INSTANCES " << m_totalTetInstanceCount;
        }
        lines.push_back(context.str());
    }
    {
        const uint64_t verticesPerCopy = fullMeshModeActive()
            ? m_fullMeshVertexCount
            : m_tetRasterVertexCount;
        const uint64_t trianglesPerCopy = fullMeshModeActive()
            ? m_fullMeshIndexCount / 3u
            : m_tetRasterIndexCount / 3u;
        const uint64_t totalVertices =
            verticesPerCopy * static_cast<uint64_t>(m_copyCount);
        const uint64_t totalTriangles =
            trianglesPerCopy * static_cast<uint64_t>(m_copyCount);

        std::ostringstream vertices;
        vertices << "RASTER VERTICES  "
                 << formatHudCount(verticesPerCopy) << "/COPY   "
                 << formatHudCount(totalVertices) << "/TOTAL";
        lines.push_back(vertices.str());

        std::ostringstream triangles;
        triangles << "RASTER TRIANGLES "
                  << formatHudCount(trianglesPerCopy) << "/COPY   "
                  << formatHudCount(totalTriangles) << "/TOTAL";
        lines.push_back(triangles.str());
    }
    if (m_gpuTimingHistoryCount == 0u)
    {
        lines.emplace_back("WARMING UP - WAITING FOR FIRST COMPLETED GPU FRAME");
    }
    else
    {
        for (uint32_t stage = 0; stage < GpuTimingStageCount; ++stage)
        {
            std::ostringstream row;
            row << std::left << std::setw(24) << stageLabels[stage]
                << std::right << std::fixed << std::setprecision(3)
                << std::setw(9) << m_gpuTimingLatestMs[stage]
                << std::setw(9) << m_gpuTimingAverageMs[stage]
                << std::setw(9) << m_gpuTimingP95Ms[stage];
            lines.push_back(row.str());
        }
    }

    {
        std::ostringstream status;
        status << "VALID FRAMES " << m_gpuTimingValidFrameCount
               << "   WINDOW " << m_gpuTimingHistoryCount
               << " OF " << GpuTimingHistoryLength
               << "   TIMER " << std::fixed << std::setprecision(3)
               << (static_cast<double>(m_gpuTimestampFrequency) / 1000000.0)
               << " MHZ";
        lines.push_back(status.str());
    }
    {
        std::ostringstream shadows;
        shadows << "GROUND " << std::fixed << std::setprecision(2)
                << (m_groundHalfExtent * 2.0f) << " X "
                << (m_groundHalfExtent * 2.0f)
                << "   SHADOW DISPATCH " << m_config.width << " X "
                << m_config.height
                << "   EARLY-OUT NON-RECEIVER";
        lines.push_back(shadows.str());
    }
    lines.emplace_back("RASTER COUNTS ARE DRAW-STREAM GEOMETRY BEFORE VIEW CLIPPING");
    lines.emplace_back("SHADOW DISPATCH IS AT MOST ONE RAY PER VISIBLE GROUND OR OBJECT PIXEL");
    lines.emplace_back("GPU FRAME EXCLUDES QUERY RESOLVE AND PRESENT");
    lines.emplace_back("TAB TOGGLE TET/FULL MODE   H TOGGLE HUD   R RESET TIMING STATS");
    lines.emplace_back("FRAME FENCE STILL SERIALIZES CPU AND GPU");

    constexpr float panelX = 8.0f;
    constexpr float panelY = 8.0f;
    constexpr float textX = 16.0f;
    constexpr float textY = 16.0f;
    constexpr float glyphWidth = 7.0f;
    constexpr float glyphHeight = 11.0f;
    constexpr float glyphAdvance = 8.0f;
    constexpr float lineAdvance = 14.0f;

    std::size_t longestLine = 0u;
    for (const std::string& line : lines)
        longestLine = std::max(longestLine, line.size());
    const float panelWidth =
        static_cast<float>(longestLine) * glyphAdvance + 24.0f;
    const float panelHeight =
        static_cast<float>(lines.size()) * lineAdvance + 20.0f;

    GpuTimingHudInstance panel = {};
    panel.positionPixels = DirectX::XMFLOAT2(panelX, panelY);
    panel.sizePixels = DirectX::XMFLOAT2(panelWidth, panelHeight);
    panel.glyphBitsLow = 0xffffffffu;
    panel.glyphBitsHigh = 0x7u;
    panel.colorRgba8 = packRgba8(8u, 12u, 18u, 210u);
    m_cpuGpuTimingHudInstances.push_back(panel);

    auto appendText = [&](const std::string& text, float x, float y, uint32_t color)
    {
        float cursorX = x;
        for (char c : text)
        {
            if (c != ' ')
            {
                const auto bits = packHudGlyphBits(c);
                GpuTimingHudInstance glyph = {};
                glyph.positionPixels = DirectX::XMFLOAT2(cursorX, y);
                glyph.sizePixels = DirectX::XMFLOAT2(glyphWidth, glyphHeight);
                glyph.glyphBitsLow = bits.first;
                glyph.glyphBitsHigh = bits.second;
                glyph.colorRgba8 = color;
                m_cpuGpuTimingHudInstances.push_back(glyph);
            }
            cursorX += glyphAdvance;
        }
    };

    for (std::size_t lineIndex = 0; lineIndex < lines.size(); ++lineIndex)
    {
        uint32_t color = packRgba8(232u, 238u, 246u, 255u);
        if (lineIndex == 0u)
            color = packRgba8(255u, 214u, 96u, 255u);
        else if (lineIndex + 3u >= lines.size())
            color = packRgba8(170u, 184u, 202u, 255u);
        appendText(
            lines[lineIndex],
            textX,
            textY + static_cast<float>(lineIndex) * lineAdvance,
            color);
    }

    if (m_cpuGpuTimingHudInstances.size() > MaxGpuTimingHudInstances)
    {
        throw std::runtime_error(
            "GPU timing HUD exceeded its fixed instance-buffer capacity.");
    }
    m_gpuTimingHudInstanceCount =
        static_cast<uint32_t>(m_cpuGpuTimingHudInstances.size());
    if (m_gpuTimingHudInstanceCount == 0u)
        return;

    const uint64_t byteCount =
        static_cast<uint64_t>(m_gpuTimingHudInstanceCount) *
        sizeof(GpuTimingHudInstance);
    writeUploadBuffer(
        m_gpuTimingHudInstanceUpload[m_frameIndex],
        m_cpuGpuTimingHudInstances.data(),
        byteCount,
        "Map GPU timing HUD instance staging buffer");
    recordUploadToDefault(
        m_gpuTimingHudInstanceBuffer,
        m_gpuTimingHudInstanceState,
        m_gpuTimingHudInstanceUpload[m_frameIndex],
        byteCount,
        D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
}

void DxrRenderer::drawGpuTimingHud()
{
    if (!m_gpuTimingHudVisible || m_gpuTimingHudInstanceCount == 0u)
        return;
    if (!m_gpuTimingHudPso || !m_gpuTimingHudRootSignature ||
        !m_gpuTimingHudInstanceBuffer.resource)
    {
        throw std::runtime_error("GPU timing HUD graphics resources are missing.");
    }

    const float constants[2] = {
        static_cast<float>(std::max(1u, m_config.width)),
        static_cast<float>(std::max(1u, m_config.height))
    };
    m_commandList->SetPipelineState(m_gpuTimingHudPso.Get());
    m_commandList->SetGraphicsRootSignature(m_gpuTimingHudRootSignature.Get());
    m_commandList->SetGraphicsRoot32BitConstants(0, 2, constants, 0);
    m_commandList->SetGraphicsRootShaderResourceView(
        1,
        m_gpuTimingHudInstanceBuffer.resource->GetGPUVirtualAddress());
    m_commandList->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    m_commandList->DrawInstanced(
        6u,
        m_gpuTimingHudInstanceCount,
        0u,
        0u);
}

void DxrRenderer::updateCameraConstants()
{
    const DirectX::XMVECTOR eye = DirectX::XMVectorSet(
        m_cameraPosition.x,
        m_cameraPosition.y,
        m_cameraPosition.z,
        1.0f);
    const DirectX::XMVECTOR forward = cameraForwardVector();
    const DirectX::XMVECTOR up = DirectX::XMVectorSet(0.0f, 1.0f, 0.0f, 0.0f);

    const float aspect = static_cast<float>(std::max<uint32_t>(1u, m_config.width)) /
        static_cast<float>(std::max<uint32_t>(1u, m_config.height));
    constexpr float FieldOfViewY = 55.0f * 3.1415926535f / 180.0f;
    const float nearPlane = std::max(1.0e-3f, m_cameraOrbitDistance * 1.0e-4f);
    const float farPlane = std::max(
        m_shadowRayMaxDistance * 2.0f,
        std::max(1000.0f, m_cameraOrbitDistance * 100.0f));

    const DirectX::XMMATRIX view = DirectX::XMMatrixLookToLH(eye, forward, up);
    const DirectX::XMMATRIX projection = DirectX::XMMatrixPerspectiveFovLH(
        FieldOfViewY,
        aspect,
        nearPlane,
        farPlane);

    Vec3 directionToLight = SampleMath::normalize({
        m_config.lightDirectionX,
        m_config.lightDirectionY,
        m_config.lightDirectionZ });
    if (SampleMath::dot(directionToLight, directionToLight) <= 1.0e-20f)
        directionToLight = { -0.40f, 0.82f, -0.38f };

    RasterConstants constants = {};
    DirectX::XMStoreFloat4x4(
        &constants.viewProjection,
        DirectX::XMMatrixTranspose(DirectX::XMMatrixMultiply(view, projection)));
    constants.directionToLightAndAmbient = DirectX::XMFLOAT4(
        directionToLight.x,
        directionToLight.y,
        directionToLight.z,
        0.20f);
    constants.baseColorAndExposure =
        DirectX::XMFLOAT4(0.24f, 0.28f, 0.20f, 1.0f);
    constants.shadowParameters = DirectX::XMFLOAT4(
        m_shadowBias,
        std::max(0.0f, std::min(1.0f, m_config.shadowStrength)),
        m_shadowRayMaxDistance,
        1.0f);
    constants.instanceLayout = DirectX::XMUINT4(
        fullMeshModeActive()
            ? m_fullMeshVertexCount
            : static_cast<uint32_t>(m_blases.size()),
        m_copyCount,
        skinnedTetNormalsEnabled() ? m_fullMeshVertexCount : 0u,
        0u);

    writeUploadBuffer(
        m_cameraUpload[m_frameIndex],
        &constants,
        sizeof(constants),
        "Map raster/shadow camera staging buffer");
    recordUploadToDefault(
        m_cameraBuffer,
        m_cameraBufferState,
        m_cameraUpload[m_frameIndex],
        sizeof(constants),
        D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);
}

void DxrRenderer::updateAndRender()
{
    const bool completingStartupFrame = static_cast<bool>(m_startupProgress);
    if (completingStartupFrame)
    {
        reportStartupProgress(
            m_lastStartupProgress,
            "Building and presenting the first interactive frame");
    }
    const auto now = std::chrono::steady_clock::now();
    const float dt = std::chrono::duration<float>(now - m_lastFrameTime).count();
    m_lastFrameTime = now;
    const float previousPlaybackTime = m_playbackTime;
    if (!m_paused) m_playbackTime += dt * m_config.playbackSpeed;
    const float motionPreviousPlaybackTime = (m_frameCounter == 0) ? m_playbackTime : previousPlaybackTime;
    updateFreeCamera(dt);

    throwIfFailed(m_commandAllocators[m_frameIndex]->Reset(), "Reset frame allocator");
    throwIfFailed(m_commandList->Reset(m_commandAllocators[m_frameIndex].Get(), nullptr), "Reset frame command list");
    recordGpuTimestamp(GpuTimestampPoint::FrameBegin);

    if (m_scene.hasSkeletalPlayback())
    {
        uploadBoneMatricesForCurrentFrame(m_playbackTime, motionPreviousPlaybackTime);
        recordGpuTimestamp(GpuTimestampPoint::AnimationUploadsEnd);
        if (fullMeshModeActive())
        {
            dispatchFullMeshSkinning();
            updateFullMeshBlases();
            buildFullMeshTlas();
            if (!m_fullMeshGpuLocalAuditCompleted)
            {
                validateGpuLocalResourcePolicy();
                m_fullMeshGpuLocalAuditCompleted = true;
            }
        }
        else
        {
            if (skinnedTetNormalsEnabled()) dispatchFullMeshSkinning(true);
            dispatchGpuCageUpdate();
            buildOrUpdateTlasFromGpuInstances();
        }
        recordGpuTimestamp(GpuTimestampPoint::TlasEnd);
    }
    else
    {
        buildOrUpdateTlasCpuFallback(
            m_playbackTime,
            motionPreviousPlaybackTime);
    }
    updateCameraConstants();
    updateGpuTimingHudInstances();
    recordGpuTimestamp(GpuTimestampPoint::FrameDataUploadsEnd);
    populateCommandList();

    throwIfFailed(m_commandList->Close(), "Close frame command list");
    ID3D12CommandList* lists[] = { m_commandList.Get() };
    m_commandQueue->ExecuteCommandLists(1, lists);
    throwIfFailed(m_swapChain->Present(m_config.vsync ? 1 : 0, 0), "Present");
    ++m_frameCounter;
    moveToNextFrame();
    if (completingStartupFrame)
    {
        reportStartupProgress(
            m_lastStartupProgress,
            "Startup frame presented; checking the final window size");
    }
}

void DxrRenderer::dispatchGroundShadows()
{
    ID3D12Resource* activeTlas = activeShadowTlasResource();
    if (!m_rtStateObject || !m_globalRootSignature || !m_rtStateProperties ||
        !m_shaderTable.resource || m_shaderTableRecordStride == 0u ||
        !activeTlas || !m_cameraBuffer.resource || !m_uavHeap)
    {
        throw std::runtime_error("Hard-shadow DXR resources are incomplete.");
    }

    ID3D12DescriptorHeap* heaps[] = { m_uavHeap.Get() };
    m_commandList->SetDescriptorHeaps(_countof(heaps), heaps);
    m_commandList->SetComputeRootSignature(m_globalRootSignature.Get());
    m_commandList->SetPipelineState1(m_rtStateObject.Get());
    m_commandList->SetComputeRootShaderResourceView(
        0,
        activeTlas->GetGPUVirtualAddress());

    D3D12_GPU_DESCRIPTOR_HANDLE colorUav =
        m_uavHeap->GetGPUDescriptorHandleForHeapStart();
    D3D12_GPU_DESCRIPTOR_HANDLE receiverSrv = colorUav;
    receiverSrv.ptr += static_cast<UINT64>(ReceiverSrvIndex) *
        m_uavDescriptorSize;
    m_commandList->SetComputeRootDescriptorTable(1, colorUav);
    m_commandList->SetComputeRootDescriptorTable(2, receiverSrv);
    m_commandList->SetComputeRootConstantBufferView(
        3,
        m_cameraBuffer.resource->GetGPUVirtualAddress());

    const D3D12_GPU_VIRTUAL_ADDRESS tableStart =
        m_shaderTable.resource->GetGPUVirtualAddress();
    D3D12_DISPATCH_RAYS_DESC dispatch = {};
    dispatch.RayGenerationShaderRecord.StartAddress = tableStart;
    dispatch.RayGenerationShaderRecord.SizeInBytes = m_shaderTableRecordStride;
    dispatch.MissShaderTable.StartAddress =
        tableStart + m_shaderTableRecordStride;
    dispatch.MissShaderTable.SizeInBytes = m_shaderTableRecordStride;
    dispatch.MissShaderTable.StrideInBytes = m_shaderTableRecordStride;
    dispatch.HitGroupTable.StartAddress =
        tableStart + static_cast<uint64_t>(m_shaderTableRecordStride) * 2ull;
    dispatch.HitGroupTable.SizeInBytes = m_shaderTableRecordStride;
    dispatch.HitGroupTable.StrideInBytes = m_shaderTableRecordStride;
    dispatch.Width = m_config.width;
    dispatch.Height = m_config.height;
    dispatch.Depth = 1u;
    m_commandList->DispatchRays(&dispatch);
}

void DxrRenderer::populateCommandList()
{
    if (!m_tetRasterPso || !m_groundRasterPso || !m_tetRasterRootSignature)
        throw std::runtime_error("Tet/ground raster pipelines were not created.");
    if (!m_depthTexture || !m_outputTexture || !m_receiverTexture ||
        m_tetRasterIndexCount == 0u || m_groundIndexCount == 0u)
    {
        throw std::runtime_error(
            "Raster targets or consolidated tet/ground geometry are missing.");
    }

    const GpuBuffer& instanceDescriptors = m_scene.hasSkeletalPlayback()
        ? m_gpuInstanceDescs
        : m_cpuInstanceDescs;
    const GpuBuffer& inverseTransposeMatrices = m_scene.hasSkeletalPlayback()
        ? m_gpuInverseTransposeMatrices
        : m_cpuInverseTransposeMatrices;
    if (!fullMeshModeActive() &&
        (!instanceDescriptors.resource || !inverseTransposeMatrices.resource ||
         !m_tetNormalTriangles.resource))
    {
        throw std::runtime_error(
            "Affine tet descriptor or inverse-transpose data is unavailable for rasterization.");
    }
    if (fullMeshModeActive() &&
        (!m_fullMeshRasterPso || !m_fullMeshRasterRootSignature ||
         !m_fullSkinnedPositions.resource || !m_fullSkinnedNormals.resource ||
         !m_fullSkinnedTangents.resource || !m_fullNormalTriangles.resource ||
         !m_fullRasterVertexBuffer.resource || !m_fullMeshIndexBuffer.resource))
    {
        throw std::runtime_error(
            "Full-skinned-mesh raster resources are unavailable.");
    }

    D3D12_VIEWPORT viewport = {};
    viewport.Width = static_cast<float>(m_config.width);
    viewport.Height = static_cast<float>(m_config.height);
    viewport.MinDepth = 0.0f;
    viewport.MaxDepth = 1.0f;
    D3D12_RECT scissor = {};
    scissor.right = static_cast<LONG>(m_config.width);
    scissor.bottom = static_cast<LONG>(m_config.height);

    D3D12_CPU_DESCRIPTOR_HANDLE offscreenRtv =
        m_rtvHeap->GetCPUDescriptorHandleForHeapStart();
    offscreenRtv.ptr += static_cast<SIZE_T>(OffscreenColorRtvIndex) *
        m_rtvDescriptorSize;
    D3D12_CPU_DESCRIPTOR_HANDLE receiverRtv =
        m_rtvHeap->GetCPUDescriptorHandleForHeapStart();
    receiverRtv.ptr += static_cast<SIZE_T>(ReceiverRtvIndex) *
        m_rtvDescriptorSize;
    const D3D12_CPU_DESCRIPTOR_HANDLE depthTarget =
        m_dsvHeap->GetCPUDescriptorHandleForHeapStart();

    std::array<D3D12_RESOURCE_BARRIER, 2> rasterTargetBarriers = {};
    uint32_t rasterTargetBarrierCount = 0u;
    if (m_outputTextureState != D3D12_RESOURCE_STATE_RENDER_TARGET)
    {
        rasterTargetBarriers[rasterTargetBarrierCount++] = transitionBarrier(
            m_outputTexture.Get(),
            m_outputTextureState,
            D3D12_RESOURCE_STATE_RENDER_TARGET);
        m_outputTextureState = D3D12_RESOURCE_STATE_RENDER_TARGET;
    }
    if (m_receiverTextureState != D3D12_RESOURCE_STATE_RENDER_TARGET)
    {
        rasterTargetBarriers[rasterTargetBarrierCount++] = transitionBarrier(
            m_receiverTexture.Get(),
            m_receiverTextureState,
            D3D12_RESOURCE_STATE_RENDER_TARGET);
        m_receiverTextureState = D3D12_RESOURCE_STATE_RENDER_TARGET;
    }
    if (rasterTargetBarrierCount != 0u)
        m_commandList->ResourceBarrier(rasterTargetBarrierCount, rasterTargetBarriers.data());

    const float clearColor[4] = { 0.035f, 0.050f, 0.075f, 1.0f };
    const float clearReceiver[4] = { 0.0f, 0.0f, 0.0f, 0.0f };
    m_commandList->ClearRenderTargetView(offscreenRtv, clearColor, 0, nullptr);
    m_commandList->ClearRenderTargetView(receiverRtv, clearReceiver, 0, nullptr);
    m_commandList->ClearDepthStencilView(
        depthTarget,
        D3D12_CLEAR_FLAG_DEPTH,
        1.0f,
        0,
        0,
        nullptr);

    m_commandList->RSSetViewports(1, &viewport);
    m_commandList->RSSetScissorRects(1, &scissor);
    const D3D12_CPU_DESCRIPTOR_HANDLE rasterTargets[2] = {
        offscreenRtv,
        receiverRtv
    };
    m_commandList->OMSetRenderTargets(
        2u,
        rasterTargets,
        FALSE,
        &depthTarget);

    if (!m_normalMapSrvHeap)
        throw std::runtime_error("Normal-map descriptor heap is unavailable.");
    ID3D12DescriptorHeap* rasterHeaps[] = { m_normalMapSrvHeap.Get() };
    m_commandList->SetDescriptorHeaps(_countof(rasterHeaps), rasterHeaps);
    const D3D12_GPU_DESCRIPTOR_HANDLE normalMapTable =
        m_normalMapSrvHeap->GetGPUDescriptorHandleForHeapStart();

    m_commandList->SetGraphicsRootSignature(m_tetRasterRootSignature.Get());
    m_commandList->SetGraphicsRootConstantBufferView(
        0,
        m_cameraBuffer.resource->GetGPUVirtualAddress());
    // GroundVS/PS do not read t0/t1. Bind valid addresses when available so the
    // shared root signature also remains valid in the full-mesh mode.
    if (instanceDescriptors.resource)
    {
        m_commandList->SetGraphicsRootShaderResourceView(
            1,
            instanceDescriptors.resource->GetGPUVirtualAddress());
    }
    if (inverseTransposeMatrices.resource)
    {
        m_commandList->SetGraphicsRootShaderResourceView(
            2,
            inverseTransposeMatrices.resource->GetGPUVirtualAddress());
    }
    m_commandList->SetGraphicsRootShaderResourceView(
        3,
        m_tetNormalTriangles.resource->GetGPUVirtualAddress());
    m_commandList->SetGraphicsRootDescriptorTable(4, normalMapTable);
    m_commandList->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);

    m_commandList->SetPipelineState(m_groundRasterPso.Get());
    m_commandList->IASetVertexBuffers(0, 1, &m_groundVertexBufferView);
    m_commandList->IASetIndexBuffer(&m_groundIndexBufferView);
    m_commandList->DrawIndexedInstanced(
        m_groundIndexCount,
        1u,
        0u,
        0,
        0u);
    recordGpuTimestamp(GpuTimestampPoint::GroundRasterEnd);

    if (fullMeshModeActive())
    {
        m_commandList->SetGraphicsRootSignature(
            m_fullMeshRasterRootSignature.Get());
        m_commandList->SetGraphicsRootConstantBufferView(
            0u,
            m_cameraBuffer.resource->GetGPUVirtualAddress());
        m_commandList->SetGraphicsRootShaderResourceView(
            1u,
            m_fullSkinnedPositions.resource->GetGPUVirtualAddress());
        m_commandList->SetGraphicsRootShaderResourceView(
            2u,
            m_fullSkinnedNormals.resource->GetGPUVirtualAddress());
        m_commandList->SetGraphicsRootShaderResourceView(
            3u,
            m_fullSkinnedTangents.resource->GetGPUVirtualAddress());
        m_commandList->SetGraphicsRootShaderResourceView(
            4u,
            m_fullNormalTriangles.resource->GetGPUVirtualAddress());
        m_commandList->SetGraphicsRootDescriptorTable(5u, normalMapTable);
        m_commandList->SetPipelineState(m_fullMeshRasterPso.Get());
        m_commandList->IASetVertexBuffers(
            0u, 1u, &m_fullRasterVertexBufferView);
        m_commandList->IASetIndexBuffer(&m_fullMeshIndexBufferView);
        m_commandList->DrawIndexedInstanced(
            m_fullMeshIndexCount,
            m_copyCount,
            0u,
            0,
            0u);
    }
    else
    {
        if (skinnedTetNormalsEnabled())
        {
            m_commandList->SetGraphicsRootShaderResourceView(5u,
                m_tetSourceNormalBindings.resource->GetGPUVirtualAddress());
            m_commandList->SetGraphicsRootShaderResourceView(6u,
                m_fullSkinnedNormals.resource->GetGPUVirtualAddress());
            m_commandList->SetGraphicsRootShaderResourceView(7u,
                m_fullSkinnedTangents.resource->GetGPUVirtualAddress());
        }
        m_commandList->SetPipelineState(skinnedTetNormalsEnabled()
            ? m_tetRasterSkinnedNormalsPso.Get() : m_tetRasterPso.Get());
        m_commandList->IASetVertexBuffers(0, 1, &m_tetRasterVertexBufferView);
        m_commandList->IASetIndexBuffer(&m_tetRasterIndexBufferView);
        m_commandList->DrawIndexedInstanced(
            m_tetRasterIndexCount,
            m_copyCount,
            0,
            0,
            0);
    }
    recordGpuTimestamp(GpuTimestampPoint::TetRasterEnd);

    std::array<D3D12_RESOURCE_BARRIER, 2> toShadow = {
        transitionBarrier(
            m_outputTexture.Get(),
            D3D12_RESOURCE_STATE_RENDER_TARGET,
            D3D12_RESOURCE_STATE_UNORDERED_ACCESS),
        transitionBarrier(
            m_receiverTexture.Get(),
            D3D12_RESOURCE_STATE_RENDER_TARGET,
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE)
    };
    m_commandList->ResourceBarrier(
        static_cast<UINT>(toShadow.size()),
        toShadow.data());
    m_outputTextureState = D3D12_RESOURCE_STATE_UNORDERED_ACCESS;
    m_receiverTextureState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;

    dispatchGroundShadows();

    D3D12_RESOURCE_BARRIER colorUavBarrier = uavBarrier(m_outputTexture.Get());
    m_commandList->ResourceBarrier(1u, &colorUavBarrier);
    D3D12_RESOURCE_BARRIER colorToHud = transitionBarrier(
        m_outputTexture.Get(),
        D3D12_RESOURCE_STATE_UNORDERED_ACCESS,
        D3D12_RESOURCE_STATE_RENDER_TARGET);
    m_commandList->ResourceBarrier(1u, &colorToHud);
    m_outputTextureState = D3D12_RESOURCE_STATE_RENDER_TARGET;
    recordGpuTimestamp(GpuTimestampPoint::ShadowRaysEnd);

    m_commandList->OMSetRenderTargets(
        1u,
        &offscreenRtv,
        FALSE,
        nullptr);
    drawGpuTimingHud();
    recordGpuTimestamp(GpuTimestampPoint::HudEnd);

    D3D12_RESOURCE_BARRIER copyBarriers[2] = {
        transitionBarrier(
            m_outputTexture.Get(),
            D3D12_RESOURCE_STATE_RENDER_TARGET,
            D3D12_RESOURCE_STATE_COPY_SOURCE),
        transitionBarrier(
            m_renderTargets[m_frameIndex].Get(),
            D3D12_RESOURCE_STATE_PRESENT,
            D3D12_RESOURCE_STATE_COPY_DEST)
    };
    m_commandList->ResourceBarrier(2u, copyBarriers);
    m_outputTextureState = D3D12_RESOURCE_STATE_COPY_SOURCE;
    m_commandList->CopyResource(
        m_renderTargets[m_frameIndex].Get(),
        m_outputTexture.Get());

    D3D12_RESOURCE_BARRIER afterCopy[3] = {
        transitionBarrier(
            m_outputTexture.Get(),
            D3D12_RESOURCE_STATE_COPY_SOURCE,
            D3D12_RESOURCE_STATE_RENDER_TARGET),
        transitionBarrier(
            m_receiverTexture.Get(),
            D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE,
            D3D12_RESOURCE_STATE_RENDER_TARGET),
        transitionBarrier(
            m_renderTargets[m_frameIndex].Get(),
            D3D12_RESOURCE_STATE_COPY_DEST,
            D3D12_RESOURCE_STATE_PRESENT)
    };
    m_commandList->ResourceBarrier(3u, afterCopy);
    m_outputTextureState = D3D12_RESOURCE_STATE_RENDER_TARGET;
    m_receiverTextureState = D3D12_RESOURCE_STATE_RENDER_TARGET;
    recordGpuTimestamp(GpuTimestampPoint::FrameEnd);
    resolveGpuTimestampsForCurrentFrame();
}

void DxrRenderer::waitForFenceCompletion(
    uint64_t fenceValue,
    const char* deviceRemovedContext)
{
    const HRESULT setEventResult = m_fence->SetEventOnCompletion(
        fenceValue,
        m_fenceEvent.get());
    if (FAILED(setEventResult))
    {
        // The queue may already own references to renderer resources. Even if
        // event registration fails, poll the fence before an exception can
        // unwind a constructor and release those resources.
        while (m_fence->GetCompletedValue() < fenceValue)
        {
            if (m_device && FAILED(m_device->GetDeviceRemovedReason()))
                break;
            Sleep(1u);
        }
        throwIfFailed(setEventResult, "SetEventOnCompletion");
    }

    std::exception_ptr deferredStartupException;
    while (true)
    {
        const DWORD timeout =
            (m_startupProgress && !deferredStartupException) ? 75u : INFINITE;
        const DWORD waitResult = WaitForSingleObject(m_fenceEvent.get(), timeout);
        if (waitResult == WAIT_OBJECT_0)
            break;
        if (waitResult == WAIT_TIMEOUT)
        {
            try
            {
                reportStartupProgress(
                    m_lastStartupProgress,
                    "Waiting for submitted startup GPU work to complete");
            }
            catch (...)
            {
                // Cancellation destroys the HWND, but submitted command lists
                // still reference renderer resources. Finish the fence drain
                // before allowing the exception to unwind the constructor or
                // first-frame call.
                deferredStartupException = std::current_exception();
            }
            continue;
        }

        const DWORD waitError = waitResult == WAIT_FAILED
            ? GetLastError()
            : ERROR_GEN_FAILURE;
        // If the event wait itself fails, preserve GPU resource lifetime with
        // direct fence polling before reporting the Win32 failure.
        while (m_fence->GetCompletedValue() < fenceValue)
            Sleep(1u);
        throwIfFailed(
            HRESULT_FROM_WIN32(waitError),
            "Wait for GPU fence event");
    }

    if (m_device)
        throwIfFailed(m_device->GetDeviceRemovedReason(), deviceRemovedContext);
    if (deferredStartupException)
        std::rethrow_exception(deferredStartupException);
}

void DxrRenderer::moveToNextFrame()
{
    const uint32_t completedFrameIndex = m_frameIndex;
    const uint64_t currentFence = m_fenceValues[m_frameIndex] + 1;
    throwIfFailed(m_commandQueue->Signal(m_fence.Get(), currentFence), "Signal fence");
    m_fenceValues[m_frameIndex] = currentFence;

    // The current sample serializes frames for simple lifetime management.
    // The CPU-visible staging allocations are already per-frame; the benchmark
    // A throughput-focused implementation should remove this wait and use them as a real upload ring.
    if (m_fence->GetCompletedValue() < currentFence)
    {
        waitForFenceCompletion(
            currentFence,
            "D3D12 device removed after frame fence");
    }

    if (m_device)
        throwIfFailed(m_device->GetDeviceRemovedReason(), "D3D12 device removed after frame fence");

    collectGpuTimingResults(completedFrameIndex);

    m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
}

void DxrRenderer::waitForGpu()
{
    if (!m_commandQueue || !m_fence) return;
    const uint64_t fenceToWait = m_fenceValues[m_frameIndex] + 1;
    throwIfFailed(m_commandQueue->Signal(m_fence.Get(), fenceToWait), "Signal fence wait");
    m_fenceValues[m_frameIndex] = fenceToWait;
    waitForFenceCompletion(
        fenceToWait,
        "D3D12 device removed while waiting for GPU");
}
