// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Declares the Win32 application boundary that owns the benchmark window,
// controls, startup progress, and per-frame mode switching.

#pragma once

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

int runSampleApplication(HINSTANCE instance);
