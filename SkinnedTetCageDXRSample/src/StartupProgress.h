// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

#include <algorithm>
#include <functional>

// Optional, platform-neutral startup reporting used by both the portable asset
// loaders and renderer front ends. Progress is normalized to [0, 1].
// An empty callback keeps existing loader/test call sites source-compatible.
using StartupProgressCallback = std::function<void(float, const char*)>;

inline void reportStartupProgress(
    const StartupProgressCallback& callback,
    float progress,
    const char* status)
{
    if (callback)
        callback(std::clamp(progress, 0.0f, 1.0f), status);
}

inline StartupProgressCallback mapStartupProgress(
    const StartupProgressCallback& callback,
    float begin,
    float end)
{
    if (!callback) return {};
    const float clampedBegin = std::clamp(begin, 0.0f, 1.0f);
    const float clampedEnd = std::max(
        clampedBegin,
        std::clamp(end, 0.0f, 1.0f));
    return [callback, clampedBegin, clampedEnd](float progress, const char* status)
    {
        const float t = std::clamp(progress, 0.0f, 1.0f);
        callback(
            clampedBegin + (clampedEnd - clampedBegin) * t,
            status);
    };
}
