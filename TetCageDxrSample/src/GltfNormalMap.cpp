// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Reads the optional glTF/GLB material and tangent-space normal-map contract for
// the keyframe viewer. It validates texture/image/sampler references and keeps
// URI resolution independent of the process working directory; mesh positions,
// cage animation, and D3D12 texture creation are owned by other modules.
//
// Reading map: decode the JSON/GLB container and buffer views, validate material
// and texture records, retain only the normal-map fields needed by fragment
// provenance, then canonicalize external image paths. WIC decode, mip creation,
// descriptor allocation, and shader sampling remain in DxrRenderer.

#include "GltfNormalMap.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace tetdxr
{
namespace
{
    namespace fs = std::filesystem;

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
            const auto found = objectValue.find(key);
            return found == objectValue.end() ? nullptr : &found->second;
        }
        int intOr(const std::string& key, int fallback) const
        {
            const Json* value = get(key);
            return value && value->isNumber()
                ? static_cast<int>(std::llround(value->numberValue))
                : fallback;
        }
        double numberOr(const std::string& key, double fallback) const
        {
            const Json* value = get(key);
            return value && value->isNumber() ? value->numberValue : fallback;
        }
        bool boolOr(const std::string& key, bool fallback) const
        {
            const Json* value = get(key);
            return value && value->isBool() ? value->boolValue : fallback;
        }
        std::string stringOr(const std::string& key, const std::string& fallback) const
        {
            const Json* value = get(key);
            return value && value->isString() ? value->stringValue : fallback;
        }
    };

    class JsonParser
    {
    public:
        explicit JsonParser(std::string text) : m_text(std::move(text)) {}

        Json parse()
        {
            skipWhitespace();
            Json value = parseValue();
            skipWhitespace();
            if (m_position != m_text.size()) fail("trailing JSON text");
            return value;
        }

    private:
        std::string m_text;
        size_t m_position = 0;

        [[noreturn]] void fail(const std::string& message) const
        {
            throw std::runtime_error(
                "glTF JSON parse error at byte " + std::to_string(m_position) + ": " + message);
        }
        char peek() const { return m_position < m_text.size() ? m_text[m_position] : '\0'; }
        char take()
        {
            if (m_position >= m_text.size()) fail("unexpected end of input");
            return m_text[m_position++];
        }
        bool consume(const char* literal)
        {
            const size_t count = std::char_traits<char>::length(literal);
            if (m_text.compare(m_position, count, literal) != 0) return false;
            m_position += count;
            return true;
        }
        void skipWhitespace()
        {
            while (m_position < m_text.size() &&
                   std::isspace(static_cast<unsigned char>(m_text[m_position])))
                ++m_position;
        }
        Json parseValue()
        {
            skipWhitespace();
            const char c = peek();
            if (c == 'n') { if (!consume("null")) fail("expected null"); return {}; }
            if (c == 't' || c == 'f')
            {
                Json value; value.type = Json::Type::Bool;
                value.boolValue = c == 't';
                if (!(c == 't' ? consume("true") : consume("false"))) fail("invalid boolean");
                return value;
            }
            if (c == '"') return parseString();
            if (c == '[') return parseArray();
            if (c == '{') return parseObject();
            if (c == '-' || (c >= '0' && c <= '9')) return parseNumber();
            fail("unexpected character");
        }
        Json parseString()
        {
            Json value; value.type = Json::Type::String;
            if (take() != '"') fail("expected string");
            while (true)
            {
                if (m_position >= m_text.size()) fail("unterminated string");
                const char c = take();
                if (c == '"') break;
                if (c != '\\')
                {
                    value.stringValue.push_back(c);
                    continue;
                }
                const char escaped = take();
                switch (escaped)
                {
                case '"': value.stringValue.push_back('"'); break;
                case '\\': value.stringValue.push_back('\\'); break;
                case '/': value.stringValue.push_back('/'); break;
                case 'b': value.stringValue.push_back('\b'); break;
                case 'f': value.stringValue.push_back('\f'); break;
                case 'n': value.stringValue.push_back('\n'); break;
                case 'r': value.stringValue.push_back('\r'); break;
                case 't': value.stringValue.push_back('\t'); break;
                case 'u':
                {
                    if (m_position + 4u > m_text.size()) fail("bad Unicode escape");
                    unsigned int code = 0;
                    for (int digit = 0; digit < 4; ++digit)
                    {
                        const char h = m_text[m_position++];
                        code <<= 4u;
                        if (h >= '0' && h <= '9') code += static_cast<unsigned int>(h - '0');
                        else if (h >= 'a' && h <= 'f') code += 10u + static_cast<unsigned int>(h - 'a');
                        else if (h >= 'A' && h <= 'F') code += 10u + static_cast<unsigned int>(h - 'A');
                        else fail("bad Unicode escape");
                    }
                    value.stringValue.push_back(code < 128u ? static_cast<char>(code) : '?');
                    break;
                }
                default: fail("invalid string escape");
                }
            }
            return value;
        }
        Json parseNumber()
        {
            const size_t begin = m_position;
            if (peek() == '-') ++m_position;
            if (peek() == '0') ++m_position;
            else
            {
                if (!std::isdigit(static_cast<unsigned char>(peek()))) fail("invalid number");
                while (std::isdigit(static_cast<unsigned char>(peek()))) ++m_position;
            }
            if (peek() == '.')
            {
                ++m_position;
                if (!std::isdigit(static_cast<unsigned char>(peek()))) fail("invalid fraction");
                while (std::isdigit(static_cast<unsigned char>(peek()))) ++m_position;
            }
            if (peek() == 'e' || peek() == 'E')
            {
                ++m_position;
                if (peek() == '+' || peek() == '-') ++m_position;
                if (!std::isdigit(static_cast<unsigned char>(peek()))) fail("invalid exponent");
                while (std::isdigit(static_cast<unsigned char>(peek()))) ++m_position;
            }
            Json value; value.type = Json::Type::Number;
            value.numberValue = std::stod(m_text.substr(begin, m_position - begin));
            return value;
        }
        Json parseArray()
        {
            Json value; value.type = Json::Type::Array;
            take(); skipWhitespace();
            if (peek() == ']') { take(); return value; }
            while (true)
            {
                value.arrayValue.push_back(parseValue());
                skipWhitespace();
                const char separator = take();
                if (separator == ']') break;
                if (separator != ',') fail("expected comma or ]");
            }
            return value;
        }
        Json parseObject()
        {
            Json value; value.type = Json::Type::Object;
            take(); skipWhitespace();
            if (peek() == '}') { take(); return value; }
            while (true)
            {
                skipWhitespace();
                if (peek() != '"') fail("expected object key");
                Json key = parseString();
                skipWhitespace();
                if (take() != ':') fail("expected colon");
                value.objectValue.emplace(std::move(key.stringValue), parseValue());
                skipWhitespace();
                const char separator = take();
                if (separator == '}') break;
                if (separator != ',') fail("expected comma or }");
            }
            return value;
        }
    };

    std::vector<uint8_t> readBinary(
        const fs::path& path,
        const std::function<void()>& heartbeat)
    {
        std::ifstream input(path, std::ios::binary);
        if (!input) throw std::runtime_error("Could not open glTF/GLB: " + path.string());
        input.seekg(0, std::ios::end);
        const std::streamoff size = input.tellg();
        if (size < 0) throw std::runtime_error("Could not determine glTF/GLB size.");
        input.seekg(0, std::ios::beg);
        std::vector<uint8_t> result(static_cast<size_t>(size));
        constexpr size_t ReadChunkBytes = 8u * 1024u * 1024u;
        size_t offset = 0;
        while (offset < result.size())
        {
            const size_t remaining = result.size() - offset;
            const size_t chunkSize = std::min(remaining, ReadChunkBytes);
            input.read(
                reinterpret_cast<char*>(result.data() + offset),
                static_cast<std::streamsize>(chunkSize));
            if (!input)
                throw std::runtime_error("Could not read complete glTF/GLB file.");
            offset += chunkSize;
            if (heartbeat) heartbeat();
        }
        return result;
    }

    uint32_t readLe32(const std::vector<uint8_t>& data, size_t offset)
    {
        if (offset + 4u > data.size()) throw std::runtime_error("Truncated GLB header/chunk.");
        return static_cast<uint32_t>(data[offset]) |
            (static_cast<uint32_t>(data[offset + 1u]) << 8u) |
            (static_cast<uint32_t>(data[offset + 2u]) << 16u) |
            (static_cast<uint32_t>(data[offset + 3u]) << 24u);
    }

    Json loadRoot(
        const fs::path& path,
        const std::function<void()>& heartbeat)
    {
        const std::vector<uint8_t> bytes = readBinary(path, heartbeat);
        std::string jsonText;
        if (bytes.size() >= 12u && readLe32(bytes, 0u) == 0x46546c67u)
        {
            if (readLe32(bytes, 4u) != 2u) throw std::runtime_error("Only GLB version 2 is supported.");
            const uint32_t declaredLength = readLe32(bytes, 8u);
            if (declaredLength > bytes.size()) throw std::runtime_error("GLB declared length exceeds the file size.");
            size_t offset = 12u;
            while (offset + 8u <= declaredLength)
            {
                const uint32_t length = readLe32(bytes, offset);
                const uint32_t type = readLe32(bytes, offset + 4u);
                offset += 8u;
                if (offset + length > declaredLength) throw std::runtime_error("GLB chunk exceeds the declared length.");
                if (type == 0x4e4f534au)
                {
                    if (!jsonText.empty()) throw std::runtime_error("GLB contains multiple JSON chunks.");
                    jsonText.assign(
                        reinterpret_cast<const char*>(bytes.data() + offset),
                        reinterpret_cast<const char*>(bytes.data() + offset + length));
                }
                offset += length;
            }
            if (jsonText.empty()) throw std::runtime_error("GLB is missing its JSON chunk.");
        }
        else
        {
            jsonText.assign(
                reinterpret_cast<const char*>(bytes.data()),
                reinterpret_cast<const char*>(bytes.data() + bytes.size()));
        }
        while (!jsonText.empty() && jsonText.back() == '\0') jsonText.pop_back();
        if (heartbeat) heartbeat();
        Json root = JsonParser(std::move(jsonText)).parse();
        if (heartbeat) heartbeat();
        if (!root.isObject()) throw std::runtime_error("glTF root must be a JSON object.");
        return root;
    }

    int hexDigit(char c)
    {
        if (c >= '0' && c <= '9') return c - '0';
        if (c >= 'a' && c <= 'f') return 10 + c - 'a';
        if (c >= 'A' && c <= 'F') return 10 + c - 'A';
        return -1;
    }

    std::string decodeUriPath(const std::string& uri)
    {
        if (uri.empty() || uri.rfind("data:", 0u) == 0u || uri.find("://") != std::string::npos)
            throw std::runtime_error("Normal images must use an external file URI.");
        std::string decoded;
        decoded.reserve(uri.size());
        for (size_t i = 0; i < uri.size(); ++i)
        {
            if (uri[i] != '%')
            {
                decoded.push_back(uri[i]);
                continue;
            }
            if (i + 2u >= uri.size()) throw std::runtime_error("Malformed percent escape in normal-image URI.");
            const int hi = hexDigit(uri[i + 1u]);
            const int lo = hexDigit(uri[i + 2u]);
            if (hi < 0 || lo < 0) throw std::runtime_error("Malformed percent escape in normal-image URI.");
            const char value = static_cast<char>((hi << 4) | lo);
            if (value == '\0') throw std::runtime_error("Normal-image URI contains an encoded NUL.");
            decoded.push_back(value);
            i += 2u;
        }
        return decoded;
    }

    float finiteFloat(double value, const char* label)
    {
        if (!std::isfinite(value) ||
            value < -static_cast<double>(std::numeric_limits<float>::max()) ||
            value > static_cast<double>(std::numeric_limits<float>::max()))
        {
            throw std::runtime_error(std::string(label) + " must be a finite float.");
        }
        return static_cast<float>(value);
    }

    struct Image { std::string uri; };
    struct Sampler
    {
        int magFilter = 9729;
        int minFilter = 9987;
        int wrapS = 10497;
        int wrapT = 10497;
    };
    struct Texture { int sampler = -1; int source = -1; };
}

NormalMapMipLevel buildNormalAwareMipLevel(
    const NormalMapMipLevel& source,
    const std::function<void()>& heartbeat)
{
    if (source.width == 0u || source.height == 0u ||
        source.rgba.size() !=
            static_cast<size_t>(source.width) * source.height * 4u)
    {
        throw std::runtime_error("Invalid RGBA8 source level for normal-aware mip generation.");
    }
    if (source.width == 1u && source.height == 1u) return source;

    NormalMapMipLevel destination;
    destination.width = std::max(1u, source.width / 2u);
    destination.height = std::max(1u, source.height / 2u);
    destination.rgba.resize(
        static_cast<size_t>(destination.width) * destination.height * 4u);

    const auto decode = [](const uint8_t* rgba)
    {
        const Float3 value{
            static_cast<float>(rgba[0]) * (2.0f / 255.0f) - 1.0f,
            static_cast<float>(rgba[1]) * (2.0f / 255.0f) - 1.0f,
            static_cast<float>(rgba[2]) * (2.0f / 255.0f) - 1.0f };
        return normalizeOr(value, { 0.0f, 0.0f, 1.0f });
    };
    const auto encode = [](float value)
    {
        const float encoded = std::clamp(value * 0.5f + 0.5f, 0.0f, 1.0f);
        return static_cast<uint8_t>(std::lround(encoded * 255.0f));
    };

    // Area-overlap box filtering maps the complete source domain onto the
    // floor-halved D3D12 destination. Unlike a fixed 2x2 kernel, this gives the
    // final row/column non-zero weight for odd dimensions (for example 3->1).
    const double sourcePerDestinationX =
        static_cast<double>(source.width) / destination.width;
    const double sourcePerDestinationY =
        static_cast<double>(source.height) / destination.height;
    for (uint32_t destinationY = 0; destinationY < destination.height; ++destinationY)
    {
        if (heartbeat && (destinationY % 256u) == 0u) heartbeat();
        const double sourceY0 = destinationY * sourcePerDestinationY;
        const double sourceY1 = (destinationY + 1u) * sourcePerDestinationY;
        const uint32_t firstSourceY = static_cast<uint32_t>(std::floor(sourceY0));
        const uint32_t lastSourceY = static_cast<uint32_t>(std::ceil(sourceY1));
        for (uint32_t destinationX = 0; destinationX < destination.width; ++destinationX)
        {
            const double sourceX0 = destinationX * sourcePerDestinationX;
            const double sourceX1 = (destinationX + 1u) * sourcePerDestinationX;
            const uint32_t firstSourceX = static_cast<uint32_t>(std::floor(sourceX0));
            const uint32_t lastSourceX = static_cast<uint32_t>(std::ceil(sourceX1));

            Float3 weightedSum{};
            double totalWeight = 0.0;
            for (uint32_t sourceY = firstSourceY;
                 sourceY < lastSourceY && sourceY < source.height;
                 ++sourceY)
            {
                const double weightY = std::max(
                    0.0,
                    std::min(sourceY1, static_cast<double>(sourceY + 1u)) -
                    std::max(sourceY0, static_cast<double>(sourceY)));
                for (uint32_t sourceX = firstSourceX;
                     sourceX < lastSourceX && sourceX < source.width;
                     ++sourceX)
                {
                    const double weightX = std::max(
                        0.0,
                        std::min(sourceX1, static_cast<double>(sourceX + 1u)) -
                        std::max(sourceX0, static_cast<double>(sourceX)));
                    const double weight = weightX * weightY;
                    const size_t sourceOffset =
                        (static_cast<size_t>(sourceY) * source.width + sourceX) * 4u;
                    weightedSum = weightedSum +
                        decode(source.rgba.data() + sourceOffset) * static_cast<float>(weight);
                    totalWeight += weight;
                }
            }
            const Float3 normal = totalWeight > 0.0
                ? normalizeOr(weightedSum, { 0.0f, 0.0f, 1.0f })
                : Float3{ 0.0f, 0.0f, 1.0f };
            const size_t destinationOffset =
                (static_cast<size_t>(destinationY) * destination.width + destinationX) * 4u;
            destination.rgba[destinationOffset + 0u] = encode(normal.x);
            destination.rgba[destinationOffset + 1u] = encode(normal.y);
            destination.rgba[destinationOffset + 2u] = encode(normal.z);
            destination.rgba[destinationOffset + 3u] = 255u;
        }
    }
    if (heartbeat) heartbeat();
    return destination;
}

GltfNormalMapPackage loadGltfNormalMapPackage(
    const std::wstring& pathText,
    const std::function<void()>& heartbeat)
{
    const fs::path sourcePath(pathText);
    const Json root = loadRoot(sourcePath, heartbeat);
    const fs::path baseDirectory = sourcePath.parent_path();

    std::vector<Image> images;
    if (const Json* jsonImages = root.get("images"))
    {
        if (!jsonImages->isArray()) throw std::runtime_error("glTF images must be an array.");
        for (const Json& jsonImage : jsonImages->arrayValue)
        {
            if (!jsonImage.isObject()) throw std::runtime_error("glTF image entry must be an object.");
            images.push_back(Image{ jsonImage.stringOr("uri", "") });
        }
    }

    std::vector<Sampler> samplers;
    if (const Json* jsonSamplers = root.get("samplers"))
    {
        if (!jsonSamplers->isArray()) throw std::runtime_error("glTF samplers must be an array.");
        for (const Json& jsonSampler : jsonSamplers->arrayValue)
        {
            if (!jsonSampler.isObject()) throw std::runtime_error("glTF sampler entry must be an object.");
            Sampler sampler;
            sampler.magFilter = jsonSampler.intOr("magFilter", sampler.magFilter);
            sampler.minFilter = jsonSampler.intOr("minFilter", sampler.minFilter);
            sampler.wrapS = jsonSampler.intOr("wrapS", sampler.wrapS);
            sampler.wrapT = jsonSampler.intOr("wrapT", sampler.wrapT);
            samplers.push_back(sampler);
        }
    }

    std::vector<Texture> textures;
    if (const Json* jsonTextures = root.get("textures"))
    {
        if (!jsonTextures->isArray()) throw std::runtime_error("glTF textures must be an array.");
        for (const Json& jsonTexture : jsonTextures->arrayValue)
        {
            if (!jsonTexture.isObject()) throw std::runtime_error("glTF texture entry must be an object.");
            textures.push_back(Texture{
                jsonTexture.intOr("sampler", -1),
                jsonTexture.intOr("source", -1) });
        }
    }

    GltfNormalMapPackage result;
    result.sourcePath = fs::weakly_canonical(sourcePath).wstring();
    std::map<fs::path, int> resolvedImageIndices;

    const Json* jsonMaterials = root.get("materials");
    if (!jsonMaterials) return result;
    if (!jsonMaterials->isArray()) throw std::runtime_error("glTF materials must be an array.");
    result.materials.reserve(jsonMaterials->arrayValue.size());

    size_t materialIndex = 0;
    for (const Json& jsonMaterial : jsonMaterials->arrayValue)
    {
        if (heartbeat && (materialIndex % 128u) == 0u) heartbeat();
        ++materialIndex;
        if (!jsonMaterial.isObject()) throw std::runtime_error("glTF material entry must be an object.");
        GltfNormalMapMaterial material;
        material.doubleSided = jsonMaterial.boolOr("doubleSided", false);

        if (const Json* pbr = jsonMaterial.get("pbrMetallicRoughness"))
        {
            if (!pbr->isObject()) throw std::runtime_error("glTF pbrMetallicRoughness must be an object.");
            if (const Json* factor = pbr->get("baseColorFactor"))
            {
                if (!factor->isArray() || factor->arrayValue.size() != 4u)
                    throw std::runtime_error("glTF baseColorFactor must contain four values.");
                float* components[4] = {
                    &material.baseColorFactor.x, &material.baseColorFactor.y,
                    &material.baseColorFactor.z, &material.baseColorFactor.w };
                for (size_t i = 0; i < 4u; ++i)
                {
                    if (!factor->arrayValue[i].isNumber())
                        throw std::runtime_error("glTF baseColorFactor must be numeric.");
                    *components[i] = finiteFloat(factor->arrayValue[i].numberValue, "glTF baseColorFactor");
                }
            }
        }

        if (const Json* normalTexture = jsonMaterial.get("normalTexture"))
        {
            if (!normalTexture->isObject()) throw std::runtime_error("glTF normalTexture must be an object.");
            const int textureIndex = normalTexture->intOr("index", -1);
            if (textureIndex < 0 || static_cast<size_t>(textureIndex) >= textures.size())
                throw std::runtime_error("glTF normalTexture.index is outside textures[].");
            if (normalTexture->intOr("texCoord", 0) != 0)
                throw std::runtime_error("TetCageDxrSample currently requires normalTexture.texCoord = 0.");
            material.normalScale = finiteFloat(
                normalTexture->numberOr("scale", 1.0), "glTF normalTexture.scale");

            const Texture& texture = textures[static_cast<size_t>(textureIndex)];
            if (texture.source < 0 || static_cast<size_t>(texture.source) >= images.size())
                throw std::runtime_error("Normal texture source is outside images[].");
            if (texture.sampler >= 0)
            {
                if (static_cast<size_t>(texture.sampler) >= samplers.size())
                    throw std::runtime_error("Normal texture sampler is outside samplers[].");
                const Sampler& sampler = samplers[static_cast<size_t>(texture.sampler)];
                if (sampler.magFilter != 9729 || sampler.minFilter != 9987 ||
                    sampler.wrapS != 10497 || sampler.wrapT != 10497)
                {
                    throw std::runtime_error(
                        "Normal texture must request linear/trilinear filtering with repeat U/V.");
                }
            }

            const std::string decodedUri = decodeUriPath(images[static_cast<size_t>(texture.source)].uri);
            fs::path resolved = fs::weakly_canonical(baseDirectory / fs::u8path(decodedUri));
            if (!fs::exists(resolved) || !fs::is_regular_file(resolved))
                throw std::runtime_error("Could not resolve external normal-map PNG: " + resolved.string());
            std::string extension = resolved.extension().string();
            std::transform(extension.begin(), extension.end(), extension.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            if (extension != ".png")
                throw std::runtime_error("Normal texture external URI must resolve to a PNG file.");

            const auto found = resolvedImageIndices.find(resolved);
            if (found != resolvedImageIndices.end())
            {
                material.normalImageIndex = found->second;
            }
            else
            {
                material.normalImageIndex = static_cast<int>(result.images.size());
                resolvedImageIndices.emplace(resolved, material.normalImageIndex);
                result.images.push_back(GltfNormalMapImage{ resolved.wstring() });
            }
        }

        result.materials.push_back(material);
    }
    if (heartbeat) heartbeat();
    return result;
}
}
