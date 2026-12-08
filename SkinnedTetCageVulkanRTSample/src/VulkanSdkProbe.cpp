// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#include "VulkanSdkProbe.h"

#include <vulkan/vulkan.h>

std::uint32_t compiledVulkanHeaderVersion()
{
#if defined(VK_HEADER_VERSION_COMPLETE)
    return VK_HEADER_VERSION_COMPLETE;
#else
    return VK_MAKE_API_VERSION(0, 1, 0, VK_HEADER_VERSION);
#endif
}
