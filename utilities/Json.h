// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Owned JSON values and a shared recursive-descent reader. Sample dialects preserve diagnostic text and progress reporting without changing glTF asset policies.

#pragma once
#include <cstdint>
#include <cmath>
#include <functional>
#include <map>
#include <string>
#include <vector>
#include <utility>

namespace sample_utilities
{
using JsonProgressCallback = std::function<void(float, const char*)>;
enum class JsonDialect { Builder, SkinnedViewer, HybridViewer };
struct Json
{
    enum class Type { Null, Bool, Number, String, Array, Object } type = Type::Null;
    bool boolValue = false;
    double numberValue = 0.0;
    std::string stringValue;
    std::vector<Json> arrayValue;
    std::map<std::string, Json> objectValue;

    bool isBool() const { return type == Type::Bool; }
    bool isNumber() const { return type == Type::Number; }
    bool isString() const { return type == Type::String; }
    bool isArray() const { return type == Type::Array; }
    bool isObject() const { return type == Type::Object; }

    const Json* get(const std::string& key) const
    {
        if (!isObject()) return nullptr;
        const auto it = objectValue.find(key);
        return it == objectValue.end() ? nullptr : &it->second;
    }
    int intOr(const std::string& key, int fallback) const
    {
        const Json* v = get(key);
        return v && v->isNumber() ? static_cast<int>(std::llround(v->numberValue)) : fallback;
    }
    std::uint64_t u64Or(const std::string& key, std::uint64_t fallback) const
    {
        const Json* v = get(key);
        return v && v->isNumber() ? static_cast<std::uint64_t>(std::llround(v->numberValue)) : fallback;
    }
    double numberOr(const std::string& key, double fallback) const
    {
        const Json* v = get(key);
        return v && v->isNumber() ? v->numberValue : fallback;
    }
    bool boolOr(const std::string& key, bool fallback) const
    {
        const Json* v = get(key);
        return v && v->isBool() ? v->boolValue : fallback;
    }
    std::string stringOr(const std::string& key, const std::string& fallback) const
    {
        const Json* v = get(key);
        return v && v->isString() ? v->stringValue : fallback;
    }
};

class JsonParser
{
public:
    explicit JsonParser(
        std::string text,
        JsonProgressCallback progress = {},
        JsonDialect dialect = JsonDialect::SkinnedViewer)
        : m_text(std::move(text)),
          m_dialect(dialect), m_progress(std::move(progress))
    {
    }

    Json parse();

private:
    std::string m_text;
    std::size_t m_pos = 0;
    JsonDialect m_dialect;
    JsonProgressCallback m_progress;
    std::size_t m_nextProgressByte = 0u;

    void reportProgress(bool force = false);

    [[noreturn]] void fail(const std::string& msg) const;
    char peek() const;
    char get();
    bool consume(const char* literal);
    void skipWs();
    Json parseValue();
    Json parseString();
    Json parseNumber();
    Json parseArray();
    Json parseObject();
};
std::vector<double> numberArray(const Json* j);
std::vector<std::uint8_t> decodeBase64(const std::string& s);
std::uint32_t readLE32(const std::vector<std::uint8_t>& data, std::size_t off);
}
