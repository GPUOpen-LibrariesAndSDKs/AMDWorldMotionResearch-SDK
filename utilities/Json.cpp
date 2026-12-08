// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared glTF JSON parsing and binary decoding. Dialects retain builder/viewer diagnostics and progress cadence; parsed documents own their strings and arrays.

#include "Json.h"
#include <algorithm>
#include <cctype>
#include <sstream>
#include <stdexcept>

namespace sample_utilities
{
Json JsonParser::parse()
{
    reportProgress(true);
    skipWs();
    Json v = parseValue();
    skipWs();
    if (m_pos != m_text.size()) fail(m_dialect == JsonDialect::Builder ? "trailing data after JSON value" : "trailing JSON text");
    reportProgress(true);
    return v;
}

void JsonParser::reportProgress(bool force)
{
    if (!m_progress || (!force && m_pos < m_nextProgressByte)) return;
    constexpr std::size_t ProgressByteStride = 1u << 20;
    const float fraction = m_text.empty()
        ? 1.0f
        : static_cast<float>(m_pos) /
            static_cast<float>(m_text.size());
    m_progress(
        std::min(1.0f, fraction),
        "Parsing GLB/GLTF JSON metadata");
    m_nextProgressByte = m_pos + ProgressByteStride;
}

void JsonParser::fail(const std::string& msg) const
{
    std::ostringstream os;
    os << "JSON parse error at byte " << m_pos << ": " << msg;
    throw std::runtime_error(os.str());
}

char JsonParser::peek() const
{ return m_pos < m_text.size() ? m_text[m_pos] : '\0'; }

char JsonParser::get()
{
    if (m_pos >= m_text.size()) fail("unexpected end of input");
    const char value = m_text[m_pos++];
    reportProgress();
    return value;
}

bool JsonParser::consume(const char* literal)
{
    const std::size_t n = std::char_traits<char>::length(literal);
    if (m_text.compare(m_pos, n, literal) == 0)
    {
        m_pos += n;
        if (m_dialect == JsonDialect::SkinnedViewer) reportProgress();
        return true;
    }
    return false;
}

void JsonParser::skipWs()
{
    while (m_pos < m_text.size() && std::isspace(static_cast<unsigned char>(m_text[m_pos]))) ++m_pos;
    reportProgress();
}

Json JsonParser::parseValue()
{
    skipWs();
    const char c = peek();
    if (c == 'n') { if (!consume("null")) fail("expected null"); Json v; v.type = Json::Type::Null; return v; }
    if (c == 't') { if (!consume("true")) fail("expected true"); Json v; v.type = Json::Type::Bool; v.boolValue = true; return v; }
    if (c == 'f') { if (!consume("false")) fail("expected false"); Json v; v.type = Json::Type::Bool; v.boolValue = false; return v; }
    if (c == '"') return parseString();
    if (c == '[') return parseArray();
    if (c == '{') return parseObject();
    if (c == '-' || (c >= '0' && c <= '9')) return parseNumber();
    fail(std::string("unexpected character '") + c + "'");
}

Json JsonParser::parseString()
{
    Json v; v.type = Json::Type::String;
    if (get() != '"') fail("expected string");
    std::string out;
    while (true)
    {
        if (m_pos >= m_text.size()) fail("unterminated string");
        char c = get();
        if (c == '"') break;
        if (c == '\\')
        {
            char e = get();
            switch (e)
            {
            case '"': out.push_back('"'); break;
            case '\\': out.push_back('\\'); break;
            case '/': out.push_back('/'); break;
            case 'b': out.push_back('\b'); break;
            case 'f': out.push_back('\f'); break;
            case 'n': out.push_back('\n'); break;
            case 'r': out.push_back('\r'); break;
            case 't': out.push_back('\t'); break;
            case 'u':
            {
                if (m_pos + 4 > m_text.size()) fail("bad unicode escape");
                int code = 0;
                for (int i = 0; i < 4; ++i)
                {
                    const char h = m_text[m_pos++];
                    code <<= 4;
                    if (h >= '0' && h <= '9') code += h - '0';
                    else if (h >= 'a' && h <= 'f') code += 10 + h - 'a';
                    else if (h >= 'A' && h <= 'F') code += 10 + h - 'A';
                    else fail("bad unicode escape");
                }
                out.push_back(code >= 0 && code < 128 ? static_cast<char>(code) : '?');
                break;
            }
            default: fail(m_dialect == JsonDialect::Builder ? "bad escape" : "bad string escape");
            }
        }
        else out.push_back(c);
    }
    v.stringValue = std::move(out);
    return v;
}

Json JsonParser::parseNumber()
{
    const std::size_t start = m_pos;
    if (peek() == '-') ++m_pos;
    if (peek() == '0') ++m_pos;
    else
    {
        if (!std::isdigit(static_cast<unsigned char>(peek()))) fail("bad number");
        while (std::isdigit(static_cast<unsigned char>(peek()))) ++m_pos;
    }
    if (peek() == '.')
    {
        ++m_pos;
        if (!std::isdigit(static_cast<unsigned char>(peek()))) fail("bad number fraction");
        while (std::isdigit(static_cast<unsigned char>(peek()))) ++m_pos;
    }
    if (peek() == 'e' || peek() == 'E')
    {
        ++m_pos;
        if (peek() == '+' || peek() == '-') ++m_pos;
        if (!std::isdigit(static_cast<unsigned char>(peek()))) fail("bad number exponent");
        while (std::isdigit(static_cast<unsigned char>(peek()))) ++m_pos;
    }
    Json v; v.type = Json::Type::Number;
    v.numberValue = std::stod(m_text.substr(start, m_pos - start));
    reportProgress();
    return v;
}

Json JsonParser::parseArray()
{
    Json v; v.type = Json::Type::Array;
    get(); skipWs();
    if (peek() == ']') { get(); return v; }
    while (true)
    {
        v.arrayValue.push_back(parseValue());
        skipWs();
        const char c = get();
        if (c == ']') break;
        if (c != ',') fail("expected comma or ]");
    }
    return v;
}

Json JsonParser::parseObject()
{
    Json v; v.type = Json::Type::Object;
    get(); skipWs();
    if (peek() == '}') { get(); return v; }
    while (true)
    {
        skipWs();
        if (peek() != '"') fail(m_dialect == JsonDialect::Builder ? "expected object key string" : "expected object key");
        Json key = parseString();
        skipWs();
        if (get() != ':') fail("expected colon");
        Json value = parseValue();
        v.objectValue.emplace(std::move(key.stringValue), std::move(value));
        skipWs();
        const char c = get();
        if (c == '}') break;
        if (c != ',') fail("expected comma or }");
    }
    return v;
}

std::vector<double> numberArray(const Json* j)
{
    std::vector<double> r;
    if (!j || !j->isArray()) return r;
    r.reserve(j->arrayValue.size());
    for (const Json& x : j->arrayValue)
    {
        if (!x.isNumber()) throw std::runtime_error("Expected numeric array");
        r.push_back(x.numberValue);
    }
    return r;
}

std::vector<std::uint8_t> decodeBase64(const std::string& s)
{
    int lookup[256];
    for (int& v : lookup) v = -1;
    for (int i = 0; i < 26; ++i) { lookup[static_cast<unsigned char>('A' + i)] = i; lookup[static_cast<unsigned char>('a' + i)] = 26 + i; }
    for (int i = 0; i < 10; ++i) lookup[static_cast<unsigned char>('0' + i)] = 52 + i;
    lookup[static_cast<unsigned char>('+')] = 62;
    lookup[static_cast<unsigned char>('/')] = 63;
    std::vector<std::uint8_t> out;
    std::uint32_t val = 0;
    int valb = -8;
    for (unsigned char c : s)
    {
        if (std::isspace(c)) continue;
        if (c == '=') break;
        const int d = lookup[c];
        if (d < 0) throw std::runtime_error("Invalid base64 data URI");
        val = (val << 6) | static_cast<std::uint32_t>(d);
        valb += 6;
        if (valb >= 0)
        {
            out.push_back(static_cast<std::uint8_t>((val >> valb) & 0xff));
            valb -= 8;
        }
    }
    return out;
}

std::uint32_t readLE32(const std::vector<std::uint8_t>& data, std::size_t off)
{
    if (off + 4 > data.size()) throw std::runtime_error("Unexpected end of GLB/buffer data");
    return static_cast<std::uint32_t>(data[off]) |
        (static_cast<std::uint32_t>(data[off + 1]) << 8) |
        (static_cast<std::uint32_t>(data[off + 2]) << 16) |
        (static_cast<std::uint32_t>(data[off + 3]) << 24);
}
}
