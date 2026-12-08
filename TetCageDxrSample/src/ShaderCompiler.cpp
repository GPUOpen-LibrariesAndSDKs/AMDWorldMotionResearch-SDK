// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Wraps runtime DXC compilation for the HLSL shaders. The sample compiles DXR
// libraries and compute shaders at startup so shader changes do not require an
// offline build step. The implementation keeps the argument array mutable because
// current IDxcCompiler3 headers expose a non-const LPCWSTR* parameter.
// -----------------------------------------------------------------------------
#include "ShaderCompiler.h"

#include <filesystem>
#include <sstream>
#include <stdexcept>

namespace tetdxr
{
void ShaderCompiler::initialize()
{
    throwIfFailed(DxcCreateInstance(CLSID_DxcUtils, IID_PPV_ARGS(&m_utils)), "DxcCreateInstance(CLSID_DxcUtils)");
    throwIfFailed(DxcCreateInstance(CLSID_DxcCompiler, IID_PPV_ARGS(&m_compiler)), "DxcCreateInstance(CLSID_DxcCompiler)");
    throwIfFailed(m_utils->CreateDefaultIncludeHandler(&m_includeHandler), "CreateDefaultIncludeHandler");
}

ComPtr<IDxcBlob> ShaderCompiler::compileInternal(const std::wstring& path, std::vector<LPCWSTR> arguments)
{
    if (!m_utils || !m_compiler)
    {
        initialize();
    }

    ComPtr<IDxcBlobEncoding> source;
    throwIfFailed(m_utils->LoadFile(path.c_str(), nullptr, &source), "DXC LoadFile");

    DxcBuffer buffer = {};
    buffer.Ptr = source->GetBufferPointer();
    buffer.Size = source->GetBufferSize();
    buffer.Encoding = DXC_CP_UTF8;

    // IDxcCompiler3::Compile takes a non-const LPCWSTR* even though it does not
    // modify the argument strings. Keep the pointer array mutable so this compiles
    // with recent Windows SDK headers, including 10.0.26100.0.
    const std::wstring includeDirectory = std::filesystem::path(path).parent_path().wstring();
    if (!includeDirectory.empty())
    {
        arguments.push_back(L"-I");
        arguments.push_back(includeDirectory.c_str());
    }

    ComPtr<IDxcResult> result;
    throwIfFailed(m_compiler->Compile(
        &buffer,
        arguments.empty() ? nullptr : arguments.data(),
        static_cast<uint32_t>(arguments.size()),
        m_includeHandler.Get(),
        IID_PPV_ARGS(&result)),
        "DXC Compile");

    ComPtr<IDxcBlobUtf8> errors;
    result->GetOutput(DXC_OUT_ERRORS, IID_PPV_ARGS(&errors), nullptr);
    if (errors && errors->GetStringLength() > 0)
    {
        OutputDebugStringA(errors->GetStringPointer());
    }

    HRESULT status = S_OK;
    throwIfFailed(result->GetStatus(&status), "DXC GetStatus");
    if (FAILED(status))
    {
        std::string message = "DXC shader compilation failed.";
        if (errors && errors->GetStringLength() > 0)
        {
            message += "\n";
            message += errors->GetStringPointer();
        }
        throw std::runtime_error(message);
    }

    ComPtr<IDxcBlob> blob;
    throwIfFailed(result->GetOutput(DXC_OUT_OBJECT, IID_PPV_ARGS(&blob), nullptr), "DXC GetOutput(DXIL)");
    return blob;
}

ComPtr<IDxcBlob> ShaderCompiler::compileLibrary(const std::wstring& path, const std::vector<std::wstring>& extraArgs)
{
    std::vector<LPCWSTR> args;
    args.push_back(path.c_str());
    args.push_back(L"-T");
    args.push_back(L"lib_6_3"); // DXR 1.0 shader-library target. No ray queries are used.
    args.push_back(L"-Zi");
    args.push_back(L"-Qembed_debug");
    args.push_back(L"-Od");
    args.push_back(L"-Wno-ignored-attributes");
    for (const std::wstring& a : extraArgs)
    {
        args.push_back(a.c_str());
    }
    return compileInternal(path, args);
}

ComPtr<IDxcBlob> ShaderCompiler::compileShader(
    const std::wstring& path,
    const std::wstring& entryPoint,
    const std::wstring& targetProfile,
    const std::vector<std::wstring>& extraArgs)
{
    std::vector<LPCWSTR> args;
    args.push_back(path.c_str());
    args.push_back(L"-E");
    args.push_back(entryPoint.c_str());
    args.push_back(L"-T");
    args.push_back(targetProfile.c_str());
    args.push_back(L"-Zi");
    args.push_back(L"-Qembed_debug");
    args.push_back(L"-Od");
    args.push_back(L"-Wno-ignored-attributes");
    for (const std::wstring& a : extraArgs)
    {
        args.push_back(a.c_str());
    }
    return compileInternal(path, args);
}
}
