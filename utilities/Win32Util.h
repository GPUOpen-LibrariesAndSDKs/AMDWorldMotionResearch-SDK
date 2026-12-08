// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

#include <stdexcept>
#include <string>
#include <sstream>
#include <windows.h>

inline void throwIfFailed(HRESULT hr, const char* what)
{
    if (FAILED(hr))
    {
        std::ostringstream os;
        os << what << " failed with HRESULT 0x" << std::hex << static_cast<unsigned long>(hr);
        throw std::runtime_error(os.str());
    }
}

inline std::wstring widen(const std::string& s)
{
    if (s.empty()) return {};

    // Convert UTF-8 command-line/file paths to Win32 wide strings.  Ask Win32
    // for the required character count first; because the input length is -1,
    // that count includes the trailing NUL.  Allocate space for the NUL during
    // the API call, then remove it from the std::wstring that C++ callers see.
    // This avoids both invalid-path silent replacement and one-character buffer
    // overflows when Win32 writes the terminator.
    const int count = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s.c_str(), -1, nullptr, 0);
    if (count <= 0) throw std::runtime_error("UTF-8 to UTF-16 path conversion failed.");
    std::wstring out(static_cast<std::size_t>(count), L'\0');
    const int written = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, s.c_str(), -1, out.data(), count);
    if (written != count) throw std::runtime_error("UTF-8 to UTF-16 path conversion failed.");
    out.resize(static_cast<std::size_t>(count - 1));
    return out;
}

inline std::string narrow(const std::wstring& s)
{
    if (s.empty()) return {};

    // Convert Win32 wide strings back to UTF-8 for diagnostics and standard C++
    // file APIs used by the loader.  As in widen(), the required byte count
    // includes the trailing NUL, so allocate for it during the Win32 call and
    // remove it before returning the std::string.
    const int count = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, s.c_str(), -1, nullptr, 0, nullptr, nullptr);
    if (count <= 0) throw std::runtime_error("UTF-16 to UTF-8 path conversion failed.");
    std::string out(static_cast<std::size_t>(count), '\0');
    const int written = WideCharToMultiByte(CP_UTF8, WC_ERR_INVALID_CHARS, s.c_str(), -1, out.data(), count, nullptr, nullptr);
    if (written != count) throw std::runtime_error("UTF-16 to UTF-8 path conversion failed.");
    out.resize(static_cast<std::size_t>(count - 1));
    return out;
}
