// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// IndexSelection.cpp
// ------------------
// Parses compact zero-based index selections for triangle exclusion.

#include "pch.h"
#include "IndexSelection.h"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace tetcage_app
{
namespace
{

int parseNonNegativeIndex(const std::string& token, const std::string& sourceLabel)
{
    if (token.empty())
    {
        throw std::runtime_error("Empty index token in " + sourceLabel + ".");
    }

    try
    {
        std::size_t parsed = 0u;
        const long long value = std::stoll(token, &parsed, 10);
        if (parsed != token.size() || value < 0 ||
            value > static_cast<long long>(std::numeric_limits<int>::max()))
        {
            throw std::invalid_argument("out of range");
        }
        return static_cast<int>(value);
    }
    catch (const std::exception&)
    {
        throw std::runtime_error(
            "Invalid zero-based index token '" + token + "' in " + sourceLabel + ".");
    }
}

std::string normalizeSelectionText(const std::string& input)
{
    std::string normalized;
    normalized.reserve(input.size());
    bool inComment = false;
    for (char c : input)
    {
        if (c == '#')
        {
            inComment = true;
            continue;
        }
        if (c == '\n' || c == '\r')
        {
            inComment = false;
            normalized.push_back(' ');
            continue;
        }
        if (inComment)
        {
            continue;
        }
        if (c == ',' || c == ';' || std::isspace(static_cast<unsigned char>(c)) != 0)
        {
            normalized.push_back(' ');
        }
        else
        {
            normalized.push_back(c);
        }
    }
    return normalized;
}

void appendToken(
    const std::string& token,
    const std::string& sourceLabel,
    std::vector<int>& destination)
{
    const std::size_t dash = token.find('-');
    if (dash == std::string::npos)
    {
        destination.push_back(parseNonNegativeIndex(token, sourceLabel));
        return;
    }

    if (dash == 0u || dash + 1u >= token.size() ||
        token.find('-', dash + 1u) != std::string::npos)
    {
        throw std::runtime_error(
            "Invalid inclusive index range '" + token + "' in " + sourceLabel + ".");
    }

    const int first = parseNonNegativeIndex(token.substr(0u, dash), sourceLabel);
    const int last = parseNonNegativeIndex(token.substr(dash + 1u), sourceLabel);
    if (last < first)
    {
        throw std::runtime_error(
            "Descending index range '" + token + "' is not allowed in " + sourceLabel + ".");
    }

    const unsigned long long count =
        static_cast<unsigned long long>(last) - static_cast<unsigned long long>(first) + 1ull;
    constexpr unsigned long long MaximumExpandedRange = 100000000ull;
    if (count > MaximumExpandedRange)
    {
        throw std::runtime_error(
            "Index range '" + token + "' in " + sourceLabel + " expands to more than 100,000,000 entries.");
    }
    if (destination.size() > std::numeric_limits<std::size_t>::max() - static_cast<std::size_t>(count))
    {
        throw std::runtime_error("Index selection size overflows size_t in " + sourceLabel + ".");
    }

    destination.reserve(destination.size() + static_cast<std::size_t>(count));
    for (int value = first; ; ++value)
    {
        destination.push_back(value);
        if (value == last)
        {
            break;
        }
    }
}

} // namespace

void appendIndexSelectionSpec(
    const std::string& spec,
    const std::string& sourceLabel,
    std::vector<int>& destination)
{
    const std::string normalized = normalizeSelectionText(spec);
    std::istringstream stream(normalized);
    std::string token;
    std::size_t countBefore = destination.size();
    while (stream >> token)
    {
        appendToken(token, sourceLabel, destination);
    }
    if (destination.size() == countBefore)
    {
        throw std::runtime_error("No indices were found in " + sourceLabel + ".");
    }
}

void appendIndexSelectionFile(
    const std::filesystem::path& path,
    std::vector<int>& destination)
{
    std::ifstream input(path, std::ios::binary);
    if (!input)
    {
        throw std::runtime_error("Could not open index selection file: " + path.string());
    }
    std::ostringstream contents;
    contents << input.rdbuf();
    if (!input.good() && !input.eof())
    {
        throw std::runtime_error("Could not read index selection file: " + path.string());
    }
    appendIndexSelectionSpec(contents.str(), path.string(), destination);
}

void sortAndUniqueIndices(std::vector<int>& values)
{
    std::sort(values.begin(), values.end());
    values.erase(std::unique(values.begin(), values.end()), values.end());
}

} // namespace tetcage_app
