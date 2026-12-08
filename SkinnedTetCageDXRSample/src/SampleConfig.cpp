// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Parses and validates the viewer command line. Keeping this policy outside the
// renderer makes file requirements, thresholds, animation selection, startup
// dimensions, playback, and qualification options auditable without following
// D3D12 setup code.

#include "SampleConfig.h"
#include "Win32Util.h"

#include <sstream>
#include <stdexcept>

namespace
{
std::string argToUtf8(const wchar_t* s) { return narrow(std::wstring(s)); }

uint32_t parseU32(const std::string& s, const char* name)
{
    const unsigned long v = std::stoul(s);
    if (v == 0 || v > 16384) throw std::runtime_error(std::string("Invalid ") + name + ": " + s);
    return static_cast<uint32_t>(v);
}

uint32_t parseNonNegativeU32(const std::string& s, const char* name)
{
    const unsigned long v = std::stoul(s);
    if (v > 16384) throw std::runtime_error(std::string("Invalid ") + name + ": " + s);
    return static_cast<uint32_t>(v);
}

float parseFloat(const std::string& s, const char* name)
{
    const float v = std::stof(s);
    if (!(v == v)) throw std::runtime_error(std::string("Invalid ") + name + ": " + s);
    return v;
}

float parseNonNegativeFloat(const std::string& s, const char* name)
{
    const float v = parseFloat(s, name);
    if (v < 0.0f) throw std::runtime_error(std::string("Invalid ") + name + ": value must be >= 0");
    return v;
}
}

std::string usageText()
{
    std::ostringstream os;
    os << "SkinnedTetCageDXRSample - DXR 1.0 tetrahedral cage ray tracing sample\n\n"
       << "Usage:\n"
       << "  SkinnedTetCageDXRSample.exe --cage cage.obj --fragments clipped_fragments.obj [--gltf character.glb] [options]\n\n"
       << "Input options:\n"
       << "  --cage <path>           Cage OBJ from SkinnedTetCageBuilder. Required records are\n"
       << "                          v and non-standard t i j k l records. The file may also\n"
       << "                          contain vw cage-skinning records and te records written\n"
       << "                          by --write-tet-reconstruction-errors.\n"
       << "  --fragments <path>      Combined clipped mini-mesh OBJ written by\n"
       << "                          --write-clipped-tet-surfaces. Groups named\n"
       << "                          clipped_tet_N use zero-based tet indices. The\n"
       << "                          optional st source IDs and serialized clipping\n"
       << "                          offset improve shared-edge detection; fm source\n"
       << "                          IDs and a zero offset are the contract fallbacks.\n"
       << "  --reconstruction-error-obj <path>\n"
       << "                          Optional colored cage OBJ written by\n"
       << "                          --write-reconstruction-error-colors. Its te records are\n"
       << "                          merged with the cage OBJ records.\n"
       << "  --gltf <path>           Animated .gltf/.glb file. Supports STEP, LINEAR, and\n"
       << "                          CUBICSPLINE TRS animation curves.\n"
       << "  --allow-missing-textures Omit absent external images for geometry/animation checks.\n"
        << "  --animation-index <n>   glTF animation index. Default: 0.\n"
       << "  --anim <path>           Optional cage-keyframe animation. Ignored with --gltf.\n"
       << "  --shader <path>         HLSL DXR library path.\n"
       << "  --tet-update-shader <p> HLSL compute shader for cage/mini-mesh skinning and\n"
       << "                          TLAS instance generation.\n\n"
       << "Dynamic BLAS selection:\n"
       << "  --dynamic-threshold <x> Initial te threshold in model-space distance units.\n"
       << "  --dynamic-reconstruction-error-threshold <x>\n"
       << "                          Descriptive alias for --dynamic-threshold. Internally\n"
       << "                          selection remains strict te > threshold. The UI maps\n"
       << "                          left/zero to exact tet-only playback with no dynamic\n"
       << "                          mini-BLAS updates and right to every positive-te tet.\n"
       << "                          Safety selectors activate only above zero.\n"
       << "  --direct-skin-poor-tets Enable the animated-tet quality safety fallback.\n"
       << "                          Current or previous inverted, non-finite, collapsed,\n"
       << "                          or badly shaped tets use a directly skinned BLAS.\n"
       << "  --direct-skin-min-volume-ratio <x>\n"
       << "                          Relative abs(det(animated))/abs(det(reference)) threshold.\n"
       << "                          Default: 1e-4. Supplying it enables the fallback.\n"
       << "  --direct-skin-min-shape-ratio <x>\n"
       << "                          Minimum altitude / maximum edge threshold. Default:\n"
       << "                          1e-3. Supplying it enables the fallback.\n"
       << "  --direct-skin-quality-threads <n>\n"
       << "                          CPU workers for mirrored quality classification.\n"
       << "                          0 = automatic, 1 = serial. Default: 0.\n\n"
       << "Playback/display options:\n"
       << "  --show-slider           Show the reconstruction-error slider and label when\n"
       << "                          available. Hidden by default; rendering settings\n"
       << "                          and keyboard threshold controls remain active.\n"
       << "  --width <n>             Window/render width.\n"
       << "  --height <n>            Window/render height.\n"
       << "  --speed <x>             Playback speed multiplier. Default: 1.0.\n"
       << "  --playback-speed <x>    Alias for --speed.\n"
       << "  --pause                 Start paused.\n"
       << "  --no-vsync              Present without vsync.\n"
       << "  --camera-distance <x>   Optional minimum orbit distance. 0 means automatic.\n\n"
       << "Automated runtime qualification:\n"
       << "  --qualification-frames <n>\n"
       << "                          Run the normal skeletal DXR path for exactly n\n"
       << "                          completed/presented frames, then exit. Requires\n"
       << "                          --gltf and --qualification-report.\n"
       << "  --qualification-report <path>\n"
       << "                          Write a versioned JSON pass/fail report. No modal\n"
       << "                          error dialog is shown in qualification mode.\n\n"
       << "Controls:\n"
       << "  Right mouse drag        Free-look camera direction.\n"
       << "  W / S                   Move camera forward / backward.\n"
       << "  A / Y                   Move camera left / right. D also moves right.\n"
       << "  Space or P              Pause/resume animation playback.\n"
       << "  M                       Toggle lit materials / hybrid tet colors. In tet-color\n"
       << "                          mode, directly skinned mini-BLASes are red and affine\n"
       << "                          tet instances use deterministic per-tet colors.\n"
       << "  [ or -                  Lower the directly skinned mini-BLAS amount.\n"
       << "  ] or +                  Raise the directly skinned mini-BLAS amount.\n"
       << "  Esc                     Exit.\n\n"
       << "The current builder defines te as the maximum, over sampled animation frames,\n"
       << "of the area-weighted RMS distance between directly skinned source samples and\n"
       << "their tet-barycentric reconstruction. The DXR sample uses this direct-error\n"
       << "field for the slider-controlled dynamic-BLAS selection. When enabled,\n"
       << "above slider zero, the animated-tet quality fallback can additionally force\n"
       << "direct skinning for inverted or near-degenerate current/previous tet poses.\n"
       << "The ray-generation shader also writes a 2D TAA motion-vector UAV:\n"
       << "xy = projectedPreviousWorld - projectedCurrentWorld in normalized UVs.\n"
       << "A temporal pass samples history at currentUv + motion. Affine hits solve\n"
       << "the current world-space hit in the current cage tet and reuse that 4D\n"
       << "coordinate in the previous cage pose; dynamic hits use triangle barycentrics.\n"
       << "The ray-tracing path uses TraceRay and DXR 1.0 triangle BLASes.\n";
    return os.str();
}

SampleConfig parseCommandLine(int argc, wchar_t** argv)
{
    SampleConfig cfg;
    for (int i = 1; i < argc; ++i)
    {
        const std::string a = argToUtf8(argv[i]);
        auto next = [&](const char* name) -> std::string
        {
            if (i + 1 >= argc) throw std::runtime_error(std::string("Missing value for ") + name);
            return argToUtf8(argv[++i]);
        };

        if (a == "--help" || a == "-h" || a == "/?") throw std::runtime_error(usageText());
        else if (a == "--cage") cfg.cageObj = next("--cage");
        else if (a == "--fragments" || a == "--micro" || a == "--mini-meshes") cfg.fragmentsObj = next("--fragments");
        else if (a == "--reconstruction-error-obj" || a == "--tet-reconstruction-error-obj" || a == "--reconstruction-error-colors")
            cfg.reconstructionErrorObj = next("--reconstruction-error-obj");
        else if (a == "--gltf" || a == "--glb" || a == "--model") cfg.gltfFile = next("--gltf");
        else if (a == "--allow-missing-textures") cfg.allowMissingTextures = true;
        else if (a == "--animation-index") cfg.animationIndex = static_cast<int>(std::stoi(next("--animation-index")));
        else if (a == "--anim" || a == "--animation") cfg.cageAnimationFile = next("--anim");
        else if (a == "--shader") cfg.shaderFile = next("--shader");
        else if (a == "--tet-update-shader" || a == "--compute-shader") cfg.tetUpdateShaderFile = next("--tet-update-shader");
        else if (a == "--width") cfg.width = parseU32(next("--width"), "width");
        else if (a == "--height") cfg.height = parseU32(next("--height"), "height");
        else if (a == "--speed" || a == "--playback-speed" || a == "--animation-speed") cfg.playbackSpeed = parseNonNegativeFloat(next("--speed"), "speed");
        else if (a == "--camera-distance") cfg.cameraDistance = parseNonNegativeFloat(next("--camera-distance"), "camera distance");
        else if (a == "--dynamic-threshold" || a == "--hybrid-threshold" ||
                 a == "--dynamic-reconstruction-error-threshold" || a == "--reconstruction-error-threshold" ||
                 a == "--dynamic-tet-threshold")
            cfg.dynamicReconstructionErrorThreshold = parseNonNegativeFloat(next("--dynamic-threshold"), "dynamic reconstruction-error threshold");
        else if (a == "--direct-skin-poor-tets" || a == "--tet-quality-fallback")
            cfg.directSkinPoorQualityTets = true;
        else if (a == "--direct-skin-min-volume-ratio" || a == "--tet-quality-min-volume-ratio")
        {
            cfg.directSkinMinimumTetVolumeRatio = parseNonNegativeFloat(next("--direct-skin-min-volume-ratio"), "direct-skin minimum tet volume ratio");
            cfg.directSkinPoorQualityTets = true;
        }
        else if (a == "--direct-skin-min-shape-ratio" || a == "--tet-quality-min-shape-ratio")
        {
            cfg.directSkinMinimumTetShapeRatio = parseNonNegativeFloat(next("--direct-skin-min-shape-ratio"), "direct-skin minimum tet shape ratio");
            cfg.directSkinPoorQualityTets = true;
        }
        else if (a == "--direct-skin-quality-threads" || a == "--tet-quality-threads")
            cfg.directSkinQualityThreadCount = parseNonNegativeU32(next("--direct-skin-quality-threads"), "direct-skin quality thread count");
        else if (a == "--qualification-frames")
            cfg.qualificationFrames = parseU32(next("--qualification-frames"), "qualification frame count");
        else if (a == "--qualification-report")
            cfg.qualificationReport = next("--qualification-report");
        else if (a == "--show-slider") cfg.showSlider = true;
        else if (a == "--pause") cfg.pause = true;
        else if (a == "--no-vsync") cfg.vsync = false;
        else throw std::runtime_error("Unknown argument: " + a + "\n\n" + usageText());
    }

    if (cfg.cageObj.empty() || cfg.fragmentsObj.empty())
    {
        throw std::runtime_error(
            "Both --cage and --fragments are required.\n\n" + usageText());
    }
    if (cfg.qualificationEnabled() != !cfg.qualificationReport.empty())
    {
        throw std::runtime_error(
            "--qualification-frames and --qualification-report must be supplied together.\n\n" +
            usageText());
    }
    if (cfg.qualificationEnabled() && cfg.gltfFile.empty())
    {
        throw std::runtime_error(
            "Runtime qualification requires --gltf/--glb skeletal playback.\n\n" +
            usageText());
    }
    return cfg;
}
