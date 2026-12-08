// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// The options here correspond to implemented affine-only behavior. This sample
// deliberately has no reconstruction-error selector or dynamic-fragment mode.

#include "VulkanSampleConfig.h"
#include "../../utilities/StringUtilities.h"
#include "VulkanShadowContract.h"

#include "Win32Util.h"

#include <sstream>
#include <stdexcept>

namespace
{
using sample_utilities::parseUnsigned;

std::string argumentToUtf8(const wchar_t* argument)
{
    return narrow(std::wstring(argument));
}


} // namespace

std::string vulkanSampleUsageText()
{
    std::ostringstream output;
    output
        << "SkinnedTetCageVulkanRTSample - Vulkan affine tet ray tracing\n\n"
        << "Usage:\n"
        << "  SkinnedTetCageVulkanRTSample.exe --cage cage.obj --fragments clipped_fragments.obj [options]\n\n"
        << "Input options:\n"
        << "  --cage <path>           Cage OBJ from SkinnedTetCageBuilder.\n"
        << "  --fragments <path>      Combined clipped mini-mesh OBJ from\n"
        << "                          --write-clipped-tet-surfaces.\n"
        << "  --gltf <path>           Optional animated .gltf or .glb asset.\n"
        << "  --allow-missing-textures Omit absent external images for geometry/animation checks.\n"
        << "  --animation-index <n>   Non-negative glTF animation index. Default: 0.\n"
        << "  --anim <path>           Optional cage-keyframe animation; ignored with --gltf.\n"
        << "\nWindow and Vulkan options:\n"
        << "  --width <pixels>        Initial client width. Default: 1280.\n"
        << "  --height <pixels>       Initial client height. Default: 720.\n"
        << "  --gpu-index <n>         Use physical device n from Vulkan enumeration.\n"
        << "  --validation            Require VK_LAYER_KHRONOS_validation.\n"
        << "  --no-validation         Disable validation, including in Debug builds.\n"
        << "  --vsync                  Use FIFO presentation (default).\n"
        << "  --shadows <on|off>     Hard directional shadows. Default: on.\n"
        << "  --no-vsync              Prefer mailbox, then immediate presentation.\n"
        << "  --frame-count <n>       Exit after n presented frames; 0 is interactive.\n"
        << "  --log-file <path>       Write UTF-8 diagnostics to this file (overwrite).\n"
        << "  --help                  Show help; with --log-file, export and exit.\n\n"
        << "Camera controls (after startup):\n"
        << "  Hold right mouse button  Look around with relative mouse movement.\n"
        << "  W/A/S/D                  Move forward/left/backward/right.\n"
        << "  Q/E                      Move down/up along the world vertical axis.\n"
        << "  Hold Shift               Move four times faster.\n"
        << "  R or Home                Reset the initial cage-framing view.\n"
        << "  Escape                   Release mouse capture and held movement.\n\n"
        << "The sample loads production assets into device-local scene buffers,\n"
        << "updates current/previous cage poses, builds immutable reference-local\n"
        << "per-tet BLASes, updates affine instances and one TLAS, traces primary\n"
        << "rays with glTF color/normal materials and optional hard shadows. The sample\n"
        << "is affine-only by design: it\n"
        << "has no representation slider, direct fragment skinning, or dynamic BLASes.\n";
    return output.str();
}

VulkanSampleConfig parseVulkanSampleCommandLine(int argc, wchar_t** argv)
{
    VulkanSampleConfig config;
    for (int index = 1; index < argc; ++index)
    {
        const std::string argument = argumentToUtf8(argv[index]);
        auto next = [&](const char* option) -> std::string
        {
            if (index + 1 >= argc)
                throw std::runtime_error(std::string("Missing value for ") + option);
            return argumentToUtf8(argv[++index]);
        };

        if (argument == "--help" || argument == "-h" || argument == "/?")
        {
            config.helpRequested = true;
        }
        else if (argument == "--cage")
        {
            config.cageObj = next("--cage");
        }
        else if (argument == "--fragments" || argument == "--micro" ||
                 argument == "--mini-meshes")
        {
            config.fragmentsObj = next("--fragments");
        }
        else if (argument == "--gltf" || argument == "--glb" ||
                 argument == "--model")
        {
            config.gltfFile = next("--gltf");
        }
        else if (argument == "--allow-missing-textures") config.allowMissingTextures = true;
        else if (argument == "--animation-index")
        {
            config.animationIndex = std::stoi(next("--animation-index"));
            if (config.animationIndex < 0)
                throw std::runtime_error("--animation-index must be non-negative.");
        }
        else if (argument == "--anim" || argument == "--animation")
        {
            config.cageAnimationFile = next("--anim");
        }
        else if (argument == "--width")
        {
            config.width = parseUnsigned(next("--width"), "--width", 320, 16384);
        }
        else if (argument == "--height")
        {
            config.height = parseUnsigned(next("--height"), "--height", 240, 16384);
        }
        else if (argument == "--gpu-index")
        {
            config.gpuIndex = parseUnsigned(
                next("--gpu-index"), "--gpu-index", 0, 1023);
        }
        else if (argument == "--validation")
        {
            config.enableValidation = true;
        }
        else if (argument == "--no-validation")
        {
            config.enableValidation = false;
        }
        else if (argument == "--shadows")
        {
            config.enableShadows = VulkanShadows::parseEnabled(next("--shadows"));
        }
        else if (argument == "--vsync")
        {
            config.enableVsync = true;
        }
        else if (argument == "--no-vsync")
        {
            config.enableVsync = false;
        }
        else if (argument == "--log-file")
        {
            config.logFile = next("--log-file");
            if (config.logFile.empty())
                throw std::runtime_error("--log-file requires a nonempty path.");
        }
        else if (argument == "--frame-count")
        {
            config.frameCount = parseUnsigned(
                next("--frame-count"), "--frame-count", 0, 1000000000);
        }
        else
        {
            throw std::runtime_error(
                "Unknown argument: " + argument + "\n\n" +
                vulkanSampleUsageText());
        }
    }

    if (!config.helpRequested &&
        (config.cageObj.empty() || config.fragmentsObj.empty()))
    {
        throw std::runtime_error(
            "Both --cage and --fragments are required.\n\n" +
            vulkanSampleUsageText());
    }
    return config;
}
