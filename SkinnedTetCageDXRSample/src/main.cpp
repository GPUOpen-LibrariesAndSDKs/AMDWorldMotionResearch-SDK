// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Minimal Unicode Win32 entry point. Window creation, startup progress, input,
// scene loading, and rendering are implemented by runSampleApplication().

#include "SampleApplication.h"

int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int)
{
    return runSampleApplication(instance);
}
