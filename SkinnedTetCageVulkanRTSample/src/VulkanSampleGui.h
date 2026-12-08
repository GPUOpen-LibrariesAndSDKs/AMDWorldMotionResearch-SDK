// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared Windows GUI entry and scrollable help for both Vulkan samples.
// Parse the Unicode process command line with shell32, initialize explicit
// file/debugger diagnostics, and preserve exception dialogs and exit codes.

#pragma once

#include "VulkanSampleDiagnostics.h"
#include "VulkanSdkProbe.h"
#include "Win32Util.h"

#include <shellapi.h>
#include <vulkan/vulkan.h>

#include <exception>
#include <memory>
#include <sstream>
#include <string>

namespace vulkan_sample_gui
{
struct LocalArgumentsDeleter
{
    void operator()(wchar_t** arguments) const noexcept { LocalFree(arguments); }
};

inline void debugRecord(const std::string& record)
{
    OutputDebugStringW(widen(record).c_str());
}

struct HelpWindow
{
    std::wstring text;
    HWND edit = nullptr;
};

inline LRESULT CALLBACK helpWindowProc(
    HWND window, UINT message, WPARAM wparam, LPARAM lparam)
{
    auto* help = reinterpret_cast<HelpWindow*>(
        GetWindowLongPtrW(window, GWLP_USERDATA));
    if (message == WM_NCCREATE)
    {
        const auto* create = reinterpret_cast<const CREATESTRUCTW*>(lparam);
        help = static_cast<HelpWindow*>(create->lpCreateParams);
        SetWindowLongPtrW(window, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(help));
    }
    switch (message)
    {
    case WM_CREATE:
        if (!help) return -1;
        help->edit = CreateWindowExW(
            WS_EX_CLIENTEDGE, L"EDIT", help->text.c_str(),
            WS_CHILD | WS_VISIBLE | WS_VSCROLL | ES_MULTILINE | ES_READONLY |
                ES_AUTOVSCROLL,
            0, 0, 0, 0, window, nullptr,
            reinterpret_cast<const CREATESTRUCTW*>(lparam)->hInstance, nullptr);
        if (!help->edit) return -1;
        SendMessageW(help->edit, WM_SETFONT,
            reinterpret_cast<WPARAM>(GetStockObject(DEFAULT_GUI_FONT)), TRUE);
        SendMessageW(help->edit, EM_SETSEL, 0, 0);
        SetFocus(help->edit);
        return 0;
    case WM_SIZE:
        if (help && help->edit)
            MoveWindow(help->edit, 0, 0, LOWORD(lparam), HIWORD(lparam), TRUE);
        return 0;
    case WM_CLOSE:
        DestroyWindow(window);
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    default:
        return DefWindowProcW(window, message, wparam, lparam);
    }
}

inline void showHelp(HINSTANCE instance, const wchar_t* title,
                     const std::string& utf8Text)
{
    HelpWindow help;
    const std::wstring text = widen(utf8Text);
    for (std::size_t index = 0; index < text.size(); ++index)
    {
        if (text[index] == L'\n' && (index == 0 || text[index - 1] != L'\r'))
            help.text += L'\r';
        help.text += text[index];
    }
    constexpr wchar_t ClassName[] = L"TetCageVulkanSampleHelpWindow";
    WNDCLASSEXW windowClass{};
    windowClass.cbSize = sizeof(windowClass);
    windowClass.lpfnWndProc = helpWindowProc;
    windowClass.hInstance = instance;
    windowClass.hCursor = LoadCursorW(nullptr, IDC_ARROW);
    windowClass.lpszClassName = ClassName;
    if (!RegisterClassExW(&windowClass) &&
        GetLastError() != ERROR_CLASS_ALREADY_EXISTS)
        throw std::runtime_error("Cannot register the Vulkan help window.");
    const HWND window = CreateWindowExW(
        0, ClassName, title, WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT, CW_USEDEFAULT, 1000, 720,
        nullptr, nullptr, instance, &help);
    if (!window) throw std::runtime_error("Cannot create the Vulkan help window.");
    ShowWindow(window, SW_SHOW);
    UpdateWindow(window);
    MSG message{};
    BOOL status = 0;
    while ((status = GetMessageW(&message, nullptr, 0, 0)) > 0)
    {
        if (message.message == WM_KEYDOWN && message.wParam == VK_ESCAPE)
            DestroyWindow(window);
        else
        {
            TranslateMessage(&message);
            DispatchMessageW(&message);
        }
    }
    if (status < 0)
    {
        if (IsWindow(window)) DestroyWindow(window);
        throw std::runtime_error("Cannot process Vulkan help window messages.");
    }
}

// Initialize the log before full CLI validation, so command-line errors can be
// captured too. Repeated --log-file follows the parser's last-value policy.
inline std::string requestedLogFile(int argc, wchar_t** argv)
{
    std::string path;
    for (int index = 1; index < argc; ++index)
    {
        if (std::wstring(argv[index]) != L"--log-file") continue;
        if (index + 1 >= argc || argv[index + 1][0] == L'\0')
            throw std::runtime_error("--log-file requires a nonempty path.");
        path = narrow(argv[++index]);
    }
    return path;
}

template<class ParseCommandLine, class UsageText, class RunApplication>
int runEntry(HINSTANCE instance, const wchar_t* title,
             ParseCommandLine parseCommandLine, UsageText usageText,
             RunApplication runApplication)
{
    auto& diagnostics = vulkanSampleDiagnostics();
    try
    {
        int argc = 0;
        std::unique_ptr<wchar_t*, LocalArgumentsDeleter> arguments(
            CommandLineToArgvW(GetCommandLineW(), &argc));
        if (!arguments)
            throw std::runtime_error("Cannot parse the Unicode process command line.");
        diagnostics.initialize(requestedLogFile(argc, arguments.get()), debugRecord);
        const auto config = parseCommandLine(argc, arguments.get());
        if (config.helpRequested)
        {
            const std::string help = usageText();
            diagnostics.log(help);
            // An explicit file makes help export usable in unattended scripts.
            if (config.logFile.empty()) showHelp(instance, title, help);
            return 0;
        }
        const std::uint32_t version = compiledVulkanHeaderVersion();
        std::ostringstream sdk;
        sdk << "Vulkan SDK headers: " << VK_API_VERSION_MAJOR(version) << '.'
            << VK_API_VERSION_MINOR(version) << '.' << VK_API_VERSION_PATCH(version);
        diagnostics.log(sdk.str());
        const int result = runApplication(instance, config);
        diagnostics.log("Sample exited with code " + std::to_string(result));
        return result;
    }
    catch (const std::exception& error)
    {
        diagnostics.log(std::string("Sample error: ") + error.what());
        try
        {
            std::string message = error.what();
            const auto separator = message.find("\n\n");
            if (separator != std::string::npos && message.find("Usage:") != std::string::npos)
                message = message.substr(0, separator) +
                    "\n\nRun with --help for command-line syntax.";
            MessageBoxW(nullptr, widen(message).c_str(), title, MB_ICONERROR | MB_OK);
        }
        catch (...)
        {
            MessageBoxW(nullptr, L"Startup failed; inspect the debugger output or requested log.",
                        title, MB_ICONERROR | MB_OK);
        }
        return 1;
    }
}
} // namespace vulkan_sample_gui
