// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// The application entry point is intentionally tiny. It parses command-line
// options, constructs App, and delegates all windowing, camera, D3D12, DXR, OBJ,
// and playback behavior to modules. This keeps main.cpp useful as a high-level
// sample-app sketch rather than a large framework file.
// -----------------------------------------------------------------------------
#include "App.h"
#include "CommandLine.h"

#include <exception>
#include <iostream>

// The sample application's entry point stays intentionally small. All Win32,
// Direct3D 12, DXR, OBJ loading, BLAS/TLAS construction, and playback logic is
// implemented in the source modules next to this file.
int WINAPI wWinMain(HINSTANCE instance, HINSTANCE, PWSTR, int showCommand)
{
    try
    {
        tetdxr::CommandLineOptions options = tetdxr::parseCommandLine(GetCommandLineW());
        if (options.showHelp)
        {
            tetdxr::printUsage();
            return 0;
        }

        tetdxr::App app(instance, showCommand, options);
        return app.run();
    }
    catch (const std::exception& e)
    {
        MessageBoxA(nullptr, e.what(), "TetCageDxrSample error", MB_ICONERROR | MB_OK);
        return 1;
    }
}
