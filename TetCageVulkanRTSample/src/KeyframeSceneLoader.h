// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

#include "StartupProgress.h"

struct TetCageScene;
struct VulkanSampleConfig;

// Loads the static clipped scene through the shared production OBJ loader,
// then attaches matching-topology cage OBJ frames to its animation stream.
TetCageScene loadKeyframeScene(
    const VulkanSampleConfig& config,
    const StartupProgressCallback& progress = {});
