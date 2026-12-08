// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Parses ordered cage OBJ/list inputs, verifies matching topology, and adapts
// them to the shared renderer scene without duplicating fragment loading.

#include "KeyframeSceneLoader.h"

#include "SceneLoader.h"
#include "VulkanSampleConfig.h"

#include <filesystem>
#include <fstream>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
struct CageFrame
{
    std::vector<SampleMath::Vec3> vertices;
    std::vector<Tet> tets;
};

std::string trim(std::string value)
{
    const std::size_t begin = value.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) return {};
    const std::size_t end = value.find_last_not_of(" \t\r\n");
    return value.substr(begin, end - begin + 1u);
}

CageFrame loadCageFrame(const std::string& path)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot open cage OBJ: " + path);
    CageFrame result;
    std::string line;
    std::size_t lineNumber = 0;
    while (std::getline(input, line))
    {
        ++lineNumber;
        std::istringstream words(line);
        std::string tag;
        words >> tag;
        if (tag == "v")
        {
            SampleMath::Vec3 vertex;
            if (!(words >> vertex.x >> vertex.y >> vertex.z))
                throw std::runtime_error(
                    "Malformed v record in " + path + " at line " +
                    std::to_string(lineNumber));
            if (!std::isfinite(vertex.x) || !std::isfinite(vertex.y) ||
                !std::isfinite(vertex.z))
            {
                throw std::runtime_error(
                    "Non-finite v record in " + path + " at line " +
                    std::to_string(lineNumber));
            }
            result.vertices.push_back(vertex);
        }
        else if (tag == "t")
        {
            Tet tet;
            if (!(words >> tet.v[0] >> tet.v[1] >> tet.v[2] >> tet.v[3]))
                throw std::runtime_error(
                    "Malformed t record in " + path + " at line " +
                    std::to_string(lineNumber));
            for (int& index : tet.v)
            {
                if (index <= 0)
                    throw std::runtime_error(
                        "Cage t indices must be positive and one-based: " + path);
                --index;
            }
            result.tets.push_back(tet);
        }
    }
    if (result.vertices.empty())
        throw std::runtime_error("Cage OBJ contains no vertices: " + path);
    return result;
}

std::vector<std::string> loadCageList(const std::string& path)
{
    std::ifstream input(path);
    if (!input) throw std::runtime_error("Cannot open cage list: " + path);
    const std::filesystem::path base =
        std::filesystem::path(path).parent_path();
    std::vector<std::string> result;
    std::string line;
    while (std::getline(input, line))
    {
        line = trim(line);
        if (line.empty() || line.front() == '#') continue;
        std::filesystem::path entry(line);
        if (entry.is_relative()) entry = base / entry;
        result.push_back(entry.lexically_normal().string());
    }
    return result;
}

bool sameTopology(const std::vector<Tet>& left, const std::vector<Tet>& right)
{
    if (left.size() != right.size()) return false;
    for (std::size_t tet = 0; tet < left.size(); ++tet)
        if (left[tet].v != right[tet].v) return false;
    return true;
}
} // namespace

TetCageScene loadKeyframeScene(
    const VulkanSampleConfig& config,
    const StartupProgressCallback& progress)
{
    std::vector<std::string> keyframes = config.cageKeyframeObjs;
    for (const std::string& list : config.cageListFiles)
    {
        const std::vector<std::string> entries = loadCageList(list);
        keyframes.insert(keyframes.end(), entries.begin(), entries.end());
    }
    if (config.restCageObj.empty() && keyframes.empty())
        throw std::runtime_error(
            "Cage lists contained no frames and no --rest-cage was supplied.");
    const std::string restPath = !config.restCageObj.empty()
        ? config.restCageObj
        : keyframes.front();

    reportStartupProgress(progress, 0.00f, "Loading rest cage and clipped mini-meshes");
    TetCageScene scene = loadTetCageScene(
        restPath,
        config.miniMeshObj,
        {},
        0,
        {},
        {},
        mapStartupProgress(progress, 0.01f, 0.50f));
    if (!config.gltfFile.empty())
    {
        scene.keyframeMaterials = GltfSkinning::loadMaterialAsset(
            config.gltfFile, mapStartupProgress(progress, 0.50f, 0.65f));
    }

    if (keyframes.empty())
    {
        scene.cageAnimation.frames.push_back(scene.restVertices);
        scene.cageAnimation.framesPerSecond =
            static_cast<float>(config.playbackFps);
        reportStartupProgress(progress, 1.00f, "Static rest-cage scene ready");
        return scene;
    }

    scene.cageAnimation.frames.clear();
    scene.cageAnimation.frames.reserve(keyframes.size());
    for (std::size_t frameIndex = 0; frameIndex < keyframes.size(); ++frameIndex)
    {
        const float begin = 0.66f + 0.33f *
            static_cast<float>(frameIndex) /
            static_cast<float>(keyframes.size());
        const std::string status = "Loading cage keyframe " +
            std::to_string(frameIndex + 1u) + " of " +
            std::to_string(keyframes.size());
        reportStartupProgress(progress, begin, status.c_str());
        CageFrame frame = loadCageFrame(keyframes[frameIndex]);
        if (frame.vertices.size() != scene.restVertices.size())
            throw std::runtime_error(
                "Cage keyframe vertex count does not match the rest cage: " +
                keyframes[frameIndex]);
        if (!frame.tets.empty() && !sameTopology(frame.tets, scene.tets))
            throw std::runtime_error(
                "Cage keyframe tet topology does not match the rest cage: " +
                keyframes[frameIndex]);
        scene.cageAnimation.frames.push_back(std::move(frame.vertices));
    }
    scene.cageAnimation.framesPerSecond =
        static_cast<float>(config.playbackFps);
    reportStartupProgress(progress, 1.00f, "Matching-topology keyframes ready");
    return scene;
}
