// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib
// Shared OBJ quality reason validation for builders and renderer asset readers.
// Version 1 keeps the same byte records; bits 4/8 add runtime volume/shape floors.
#pragma once
namespace sample_utilities
{
inline constexpr unsigned int skeletonAdaptiveQualityReasonMask = 15u;
inline constexpr bool validSkeletonAdaptiveQualityReasons(unsigned int reasons) noexcept
{ return (reasons & ~skeletonAdaptiveQualityReasonMask) == 0u; }
}
