// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Parses and validates every benchmark launch option, including instance-grid
// dimensions, animation rate, source/cage assets, shadow settings, timing mode,
// and debug features. No GPU work begins until this contract is valid.

#include "SampleConfig.h"
#include "Win32Util.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace
{
std::string argToUtf8(const wchar_t* s) { return narrow(std::wstring(s)); }

uint32_t parseU32(const std::string& s, const char* name, uint32_t maximum = 16384u)
{
    const unsigned long v = std::stoul(s);
    if (v == 0 || v > maximum)
        throw std::runtime_error(std::string("Invalid ") + name + ": " + s);
    return static_cast<uint32_t>(v);
}



uint32_t parseAnyU32(const std::string& s, const char* name)
{
    std::size_t parsed = 0;
    const unsigned long v = std::stoul(s, &parsed, 0);
    if (parsed != s.size() || v > 0xfffffffful)
        throw std::runtime_error(std::string("Invalid ") + name + ": " + s);
    return static_cast<uint32_t>(v);
}

float parseFloat(const std::string& s, const char* name)
{
    const float v = std::stof(s);
    if (!std::isfinite(v))
        throw std::runtime_error(std::string("Invalid ") + name + ": " + s);
    return v;
}

float parseNonNegativeFloat(const std::string& s, const char* name)
{
    const float v = parseFloat(s, name);
    if (v < 0.0f)
        throw std::runtime_error(std::string("Invalid ") + name + ": value must be >= 0");
    return v;
}

void parseFloat3(
    const std::string& value,
    float& x,
    float& y,
    float& z,
    const char* name)
{
    const std::size_t first = value.find(',');
    const std::size_t second = first == std::string::npos
        ? std::string::npos
        : value.find(',', first + 1u);
    if (first == std::string::npos || second == std::string::npos ||
        value.find(',', second + 1u) != std::string::npos)
    {
        throw std::runtime_error(std::string("Invalid ") + name +
            ": expected x,y,z.");
    }
    x = parseFloat(value.substr(0, first), name);
    y = parseFloat(value.substr(first + 1u, second - first - 1u), name);
    z = parseFloat(value.substr(second + 1u), name);
    const double lengthSquared = static_cast<double>(x) * x +
        static_cast<double>(y) * y + static_cast<double>(z) * z;
    if (!(lengthSquared > 1.0e-20))
        throw std::runtime_error(std::string("Invalid ") + name +
            ": direction must be non-zero.");
}

void parseGrid(const std::string& value, uint32_t& columns, uint32_t& rows)
{
    const std::size_t separator = value.find_first_of(",xX");
    if (separator == std::string::npos || separator == 0 || separator + 1 >= value.size())
        throw std::runtime_error("Invalid instance grid: expected <columns>,<rows> or <columns>x<rows>.");
    columns = parseU32(value.substr(0, separator), "instance grid columns", 4096u);
    rows = parseU32(value.substr(separator + 1), "instance grid rows", 4096u);
}

void chooseAutomaticGrid(uint32_t instanceCount, uint32_t& columns, uint32_t& rows)
{
    columns = static_cast<uint32_t>(std::ceil(std::sqrt(static_cast<double>(instanceCount))));
    columns = std::max(1u, columns);
    rows = (instanceCount + columns - 1u) / columns;
}
}

std::string usageText()
{
    std::ostringstream os;
    os << "HybridRasterDXRTetCageSample - tet/full raster and hard-shadow comparison\n\n"
       << "Usage:\n"
       << "  HybridRasterDXRTetCageSample.exe --cage cage.obj --fragments clipped_fragments.obj [--gltf character.glb] [options]\n\n"
       << "Required input:\n"
       << "  --cage <path>           Cage OBJ from SkinnedTetCageBuilder.\n"
       << "  --fragments <path>      Combined clipped mini-mesh OBJ from\n"
       << "                          --write-clipped-tet-surfaces.\n\n"
       << "Animation input:\n"
       << "  --gltf <path>           Animated .gltf/.glb source used to skin the cages.\n"
       << "  --animation-index <n>   glTF animation index. Default: 0.\n"
       << "  --anim <path>           Optional cage-keyframe animation without glTF.\n"
       << "  --speed <x>             Playback speed multiplier. Default: 1.0.\n"
       << "  --pause                 Start paused.\n\n"
       << "Copy/grid options:\n"
       << "  --instances <n>         Number of animated copies. Default: 16.\n"
       << "  --instance-grid <c,r>   XZ grid dimensions. Default: 4,4.\n"
       << "                          The grid capacity must cover --instances.\n"
       << "  --instance-spacing <x>  Center-to-center XZ spacing in model units.\n"
       << "                          Default: automatic from animated bounds.\n"
       << "  --phase-seed <n>        Deterministic phase seed; decimal or 0x... .\n"
       << "  --synchronized-animation-phases\n"
       << "                          Give every copy the same animation phase.\n"
       << "  --independent-animation-phases\n"
       << "                          Restore deterministic per-copy phases (default).\n\n"
       << "  --tet-normal-mode <affine|skinned>\n"
       << "                          Initial tet shading; affine default. N toggles at runtime.\n"
       << "Shader/display options:\n"
       << "  --raster-shader <path>  Tet/ground raster VS/PS HLSL file.\n"
       << "  --shadow-shader <path>  Shadow-only DXR HLSL library.\n"
       << "  --tet-update-shader <p> Cage-skinning and instance-generation compute HLSL.\n"
       << "  --full-mesh-shader <p> Full-mesh skinning and raster HLSL file.\n"
       << "  --hud-shader <path>     GPU timing HUD VS/PS HLSL file.\n"
       << "  --mode tet|full         Initial representation. Default: tet.\n"
       << "  --width <n>             Window/render width. Default: 1280.\n"
       << "  --height <n>            Window/render height. Default: 720.\n"
       << "  --no-vsync              Present without vsync.\n"
       << "  --no-gpu-timing-hud     Start with the timestamp HUD hidden.\n"
       << "  --camera-distance <x>   Optional minimum camera-fit distance.\n\n"
       << "Ground and shadow options:\n"
       << "  --ground-y <x>          Explicit ground height; objects are shifted so their\n"
       << "                          animation-wide lower Y touches it.\n"
       << "  --ground-size <x>       Full square ground size. Default: automatic.\n"
       << "  --shadow-bias <x>       Receiver-to-light ray origin offset. Default: automatic.\n"
       << "  --shadow-strength <x>   Occluded darkening in [0,1]. Default: 0.72.\n"
       << "  --light-direction x,y,z Direction from receiver toward light.\n\n"
       << "Controls:\n"
       << "  Right mouse drag        Free-look camera direction.\n"
       << "  W / S                   Move forward / backward.\n"
       << "  A / Y or D              Move left / right.\n"
       << "  Space or P              Pause/resume animation.\n"
       << "  H                       Toggle the GPU timing HUD.\n"
       << "  R                       Reset rolling GPU timing statistics.\n"
       << "  N                       Switch source-skinned / tet-animated normals.\n"
       << "  Tab                     Toggle tet-animated and full-skinned modes.\n"
       << "  Esc                     Exit.\n\n"
       << "Current scope:\n"
       << "  * defaults to 16 independently animated copies on a 4 x 4 grid;\n"
       << "  * keeps one consolidated clipped-surface VB/IB and one object draw;\n"
       << "  * writes copy-major TLAS descriptors as\n"
       << "      copyIndex * compactTetCount + compactTetIndex;\n"
       << "  * raises only DrawIndexedInstanced::InstanceCount for primary visibility;\n"
       << "  * affine tet deformation and shared static mini-BLASes only;\n"
       << "  * renderer-visible uploadable buffers use DEFAULT heaps;\n"
       << "  * UPLOAD heaps are staging-only;\n"
       << "  * records timestamp boundaries for animation uploads, cage skinning,\n"
       << "    affine descriptor generation, AS preparation, TLAS construction,\n"
       << "    rasterization, HUD rendering, and total GPU frame work;\n"
       << "  * displays last-frame, rolling-average, and p95 GPU timings;\n"
       << "  * displays per-copy and full-draw raster vertex/triangle counts;\n"
       << "  * reconstructs COLOR_0 times baseColorFactor from source-triangle IDs;\n"
       << "  * rasterizes ground and object receivers, including self/inter-object\n"
       << "    opaque hard shadows;\n"
       << "  * adds a properly skinned full source-mesh mode with one independently\n"
       << "    updateable full-object BLAS per copy;\n"
       << "  * builds each full BLAS with ALLOW_UPDATE | PREFER_FAST_BUILD and\n"
       << "    performs in-place PERFORM_UPDATE work every active full-mode frame;\n"
       << "  * Tab switches the complete raster and shadow representation and resets\n"
       << "    rolling timing statistics so the HUD remains mode-specific;\n"
       << "  * authoritative memory accounting, CSV export,\n"
       << "    and frames-in-flight remain future work.\n"
       << "Dynamic-threshold and poor-tet fallback arguments remain accepted for\n"
       << "source compatibility but intentionally have no effect in this sample.\n";
    return os.str();
}

SampleConfig parseCommandLine(int argc, wchar_t** argv)
{
    SampleConfig cfg;
    bool instanceCountExplicit = false;

    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argToUtf8(argv[i]);
        auto next = [&](const char* name) -> std::string
        {
            if (i + 1 >= argc)
                throw std::runtime_error(std::string("Missing value for ") + name);
            return argToUtf8(argv[++i]);
        };

        if (a == "--help" || a == "-h" || a == "/?") throw std::runtime_error(usageText());
        else if (a == "--cage") cfg.cageObj = next("--cage");
        else if (a == "--fragments" || a == "--micro" || a == "--mini-meshes") cfg.fragmentsObj = next("--fragments");
        else if (a == "--gltf" || a == "--glb" || a == "--model") cfg.gltfFile = next("--gltf");
        else if (a == "--animation-index") cfg.animationIndex = static_cast<int>(std::stoi(next("--animation-index")));
        else if (a == "--anim" || a == "--animation") cfg.cageAnimationFile = next("--anim");
        else if (a == "--raster-shader") cfg.rasterShaderFile = next("--raster-shader");
        else if (a == "--shadow-shader" || a == "--dxr-shader" || a == "--shader")
            cfg.shaderFile = next("--shadow-shader");
        else if (a == "--tet-update-shader" || a == "--compute-shader") cfg.tetUpdateShaderFile = next("--tet-update-shader");
        else if (a == "--full-mesh-shader") cfg.fullMeshShaderFile = next("--full-mesh-shader");
        else if (a == "--hud-shader" || a == "--gpu-timing-hud-shader") cfg.gpuTimingHudShaderFile = next("--hud-shader");
        else if (a == "--mode" || a == "--render-mode")
        {
            std::string mode = next("--mode");
            std::transform(mode.begin(), mode.end(), mode.begin(),
                [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            if (mode == "tet" || mode == "tet-animated" || mode == "tetanimated")
                cfg.startFullMeshMode = false;
            else if (mode == "full" || mode == "full-mesh" || mode == "fullmesh")
                cfg.startFullMeshMode = true;
            else
                throw std::runtime_error("Invalid --mode value: expected tet or full.");
        }
        else if (a == "--tet-normal-mode")
        {
            const std::string mode = next("--tet-normal-mode");
            if (mode == "affine") cfg.tetNormalMode = TetNormalMode::Affine;
            else if (mode == "skinned") cfg.tetNormalMode = TetNormalMode::Skinned;
            else throw std::runtime_error("Invalid --tet-normal-mode: expected affine or skinned.");
        }
        else if (a == "--width") cfg.width = parseU32(next("--width"), "width");
        else if (a == "--height") cfg.height = parseU32(next("--height"), "height");
        else if (a == "--speed" || a == "--playback-speed" || a == "--animation-speed") cfg.playbackSpeed = parseNonNegativeFloat(next("--speed"), "speed");
        else if (a == "--camera-distance") cfg.cameraDistance = parseNonNegativeFloat(next("--camera-distance"), "camera distance");
        else if (a == "--ground-y")
        {
            cfg.groundY = parseFloat(next("--ground-y"), "ground y");
            cfg.groundYOverride = true;
        }
        else if (a == "--ground-size" || a == "--ground-extent")
            cfg.groundSize = parseNonNegativeFloat(next("--ground-size"), "ground size");
        else if (a == "--shadow-bias")
            cfg.shadowBias = parseNonNegativeFloat(next("--shadow-bias"), "shadow bias");
        else if (a == "--shadow-strength")
        {
            cfg.shadowStrength = parseNonNegativeFloat(next("--shadow-strength"), "shadow strength");
            if (cfg.shadowStrength > 1.0f)
                throw std::runtime_error("Invalid shadow strength: value must be <= 1");
        }
        else if (a == "--light-direction" || a == "--direction-to-light")
            parseFloat3(next("--light-direction"), cfg.lightDirectionX,
                cfg.lightDirectionY, cfg.lightDirectionZ, "light direction");
        else if (a == "--instances" || a == "--instance-count" || a == "--copies")
        {
            cfg.instanceCount = parseU32(next("--instances"), "instance count", 4096u);
            instanceCountExplicit = true;
        }
        else if (a == "--instance-grid" || a == "--grid")
        {
            parseGrid(next("--instance-grid"), cfg.instanceGridColumns, cfg.instanceGridRows);
            cfg.instanceGridExplicit = true;
        }
        else if (a == "--instance-spacing" || a == "--grid-spacing")
            cfg.instanceSpacing = parseNonNegativeFloat(next("--instance-spacing"), "instance spacing");
        else if (a == "--phase-seed" || a == "--animation-phase-seed")
            cfg.animationPhaseSeed = parseAnyU32(next("--phase-seed"), "phase seed");
        else if (a == "--synchronized-animation-phases" || a == "--synchronized-phases")
            cfg.independentAnimationPhases = false;
        else if (a == "--independent-animation-phases" || a == "--independent-phases")
            cfg.independentAnimationPhases = true;
        else if (a == "--pause") cfg.pause = true;
        else if (a == "--no-gpu-timing-hud" || a == "--no-hud") cfg.gpuTimingHud = false;
        else if (a == "--gpu-timing-hud" || a == "--hud") cfg.gpuTimingHud = true;
        else if (a == "--no-vsync") cfg.vsync = false;
        else throw std::runtime_error("Unknown argument: " + a + "\n\n" + usageText());
    }

    if (cfg.cageObj.empty() || cfg.fragmentsObj.empty())
        throw std::runtime_error("Both --cage and --fragments are required.\n\n" + usageText());

    if (cfg.tetNormalMode == TetNormalMode::Skinned && cfg.gltfFile.empty())
        throw std::runtime_error("--tet-normal-mode skinned requires --gltf source attributes.");

    if (!cfg.instanceGridExplicit)
    {
        chooseAutomaticGrid(cfg.instanceCount, cfg.instanceGridColumns, cfg.instanceGridRows);
    }
    else
    {
        const uint64_t capacity = static_cast<uint64_t>(cfg.instanceGridColumns) * cfg.instanceGridRows;
        if (!instanceCountExplicit)
        {
            if (capacity > 4096u)
                throw std::runtime_error("Explicit instance grid exceeds the supported 4096-copy benchmark limit.");
            cfg.instanceCount = static_cast<uint32_t>(capacity);
        }
        else if (capacity < cfg.instanceCount)
        {
            throw std::runtime_error("The explicit instance grid does not contain enough cells for --instances.");
        }
    }

    return cfg;
}
