// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared diagnostics for both GUI Vulkan executables. File output is opt-in;
// an optional debugger sink receives the same records. Progress is monotonic
// and logged once per displayed percentage while native UI status stays live.

#pragma once

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <string>

class VulkanSampleDiagnostics
{
public:
    using DebugSink = void (*)(const std::string&);

    void initialize(const std::string& utf8Path, DebugSink debugSink = nullptr)
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_debugSink = debugSink;
        m_file.close();
        m_file.clear();
        m_lastProgressPercentage = -1;
        if (!utf8Path.empty())
        {
            m_file.open(std::filesystem::u8path(utf8Path),
                        std::ios::out | std::ios::trunc | std::ios::binary);
            if (!m_file)
                throw std::runtime_error("Cannot create diagnostics log: " + utf8Path);
        }
    }

    // Vulkan's C debug callback must never propagate a C++ exception.
    void log(const std::string& message) noexcept
    {
        try
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            writeUnlocked(message);
        }
        catch (...) {}
    }

    void progress(int displayedPercentage, const char* status) noexcept
    {
        try
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            const int percentage = std::clamp(displayedPercentage, 0, 100);
            if (percentage <= m_lastProgressPercentage) return;
            m_lastProgressPercentage = percentage;
            writeUnlocked("[" + std::to_string(percentage) + "%] " +
                          (status ? status : "Working"));
        }
        catch (...) {}
    }

private:
    void writeUnlocked(const std::string& message)
    {
        const std::string record = message + '\n';
        if (m_file.is_open())
        {
            m_file << record;
            m_file.flush();
        }
        if (m_debugSink) m_debugSink(record);
    }

    std::mutex m_mutex;
    std::ofstream m_file;
    DebugSink m_debugSink = nullptr;
    int m_lastProgressPercentage = -1;
};

inline VulkanSampleDiagnostics& vulkanSampleDiagnostics()
{
    static VulkanSampleDiagnostics diagnostics;
    return diagnostics;
}
