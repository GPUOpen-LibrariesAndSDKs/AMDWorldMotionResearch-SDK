// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Minimal Unicode Win32 entry point. The application module owns setup,
// controls, startup progress, and the benchmark render loop.

#include "SampleApplication.h"

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int)
{
    return runSampleApplication(instance);
}
