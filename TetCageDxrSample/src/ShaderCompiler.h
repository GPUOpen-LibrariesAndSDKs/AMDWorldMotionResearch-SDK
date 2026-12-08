// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Declares the small DXC wrapper used by the renderer. It owns IDxcUtils,
// IDxcCompiler3, and the include handler, and returns compiled shader blobs for
// both lib_6_3 raytracing libraries and cs_6_3 compute shaders.
// -----------------------------------------------------------------------------

#include "D3D12Helpers.h"

#include <dxcapi.h>

#include <string>
#include <vector>

namespace tetdxr
{
    class ShaderCompiler
    {
    public:
        void initialize();
        ComPtr<IDxcBlob> compileLibrary(const std::wstring& path, const std::vector<std::wstring>& extraArgs = {});
        ComPtr<IDxcBlob> compileShader(
            const std::wstring& path,
            const std::wstring& entryPoint,
            const std::wstring& targetProfile,
            const std::vector<std::wstring>& extraArgs = {});

    private:
        ComPtr<IDxcBlob> compileInternal(
            const std::wstring& path,
            std::vector<LPCWSTR> arguments);

        ComPtr<IDxcUtils> m_utils;
        ComPtr<IDxcCompiler3> m_compiler;
        ComPtr<IDxcIncludeHandler> m_includeHandler;
    };
}
