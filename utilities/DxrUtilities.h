// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared Windows DXR camera, buffer and swap-chain helpers. Borrowed reference views retain renderer state without heap allocations or copied camera ownership.

#pragma once
#include "SampleMath.h"
#include <algorithm>
#include <cstdint>
#include "Win32Util.h"
#include <d3d12.h>
#include <dxgi1_6.h>
#include <DirectXMath.h>
#include <wrl/client.h>

namespace sample_utilities
{
namespace dxr
{
// Stateless barriers and AS sizing share one implementation across DXR viewers.
inline uint64_t alignTo(uint64_t value, uint64_t alignment)
{
    return (value + alignment - 1) & ~(alignment - 1);
}

inline D3D12_RESOURCE_BARRIER transitionBarrier(ID3D12Resource* resource, D3D12_RESOURCE_STATES before, D3D12_RESOURCE_STATES after)
{
    D3D12_RESOURCE_BARRIER b = {};
    b.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    b.Flags = D3D12_RESOURCE_BARRIER_FLAG_NONE;
    b.Transition.pResource = resource;
    b.Transition.Subresource = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
    b.Transition.StateBefore = before;
    b.Transition.StateAfter = after;
    return b;
}

inline D3D12_RESOURCE_BARRIER uavBarrier(ID3D12Resource* resource)
{
    D3D12_RESOURCE_BARRIER b = {};
    b.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV;
    b.UAV.pResource = resource;
    return b;
}

inline uint64_t alignedAccelerationStructureBytes(uint64_t size)
{
    if (size == 0)
        return 0;
    return alignTo(size, D3D12_RAYTRACING_ACCELERATION_STRUCTURE_BYTE_ALIGNMENT);
}

inline void validateAccelerationPrebuildInfo(const D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO& info, const char* context)
{
    // GetRaytracingAccelerationStructurePrebuildInfo() returns zero sizes when
    // the input description is invalid or unsupported.  Building an AS with
    // zero-sized result/scratch buffers usually fails later on the command list
    // with a much less helpful DEVICE_HUNG, so fail close to the source.
    if (info.ResultDataMaxSizeInBytes == 0 || info.ScratchDataSizeInBytes == 0)
    {
        std::ostringstream os;
        os << context << " produced invalid prebuild sizes: result="
           << info.ResultDataMaxSizeInBytes << " scratch=" << info.ScratchDataSizeInBytes
           << " updateScratch=" << info.UpdateScratchDataSizeInBytes;
        throw std::runtime_error(os.str());
    }
}

inline uint64_t requiredInitialBuildScratchBytes(const D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO& info)
{
    return alignedAccelerationStructureBytes(info.ScratchDataSizeInBytes);
}

inline uint64_t requiredBuildOrUpdateScratchBytes(const D3D12_RAYTRACING_ACCELERATION_STRUCTURE_PREBUILD_INFO& info)
{
    // A BLAS created with ALLOW_UPDATE still needs the full initial-build
    // scratch size for the first BuildRaytracingAccelerationStructure call.
    // UpdateScratchDataSizeInBytes is only valid once a SourceAccelerationStructure
    // exists and PERFORM_UPDATE is set.  The dynamic mini-mesh BLAS path builds
    // at load time and updates selected high-score tets at runtime, so its
    // persistent scratch buffer must be large enough for both operations.
    return alignedAccelerationStructureBytes(std::max(info.ScratchDataSizeInBytes, info.UpdateScratchDataSizeInBytes));
}

struct FreeCameraView
{
    math::Vec3& m_cameraPosition;
    const math::Vec3& m_cameraTarget;
    float m_cameraOrbitDistance;
    float& m_cameraPitch;
    float& m_cameraYaw;
    float& m_cameraMoveSpeed;
    bool& m_mouseLook;
    POINT& m_lastMouse;
    bool& m_moveForward;
    bool& m_moveBackward;
    bool& m_moveLeft;
    bool& m_moveRight;
};

void initializeFreeCameraFromFit(FreeCameraView camera);
DirectX::XMVECTOR cameraForwardVector(float pitch, float yaw);
DirectX::XMVECTOR cameraRightVector(float pitch, float yaw);
void setKeyState(FreeCameraView camera, WPARAM key, bool down);
void beginMouseLook(FreeCameraView camera, int x, int y);
void endMouseLook(FreeCameraView camera);
void mouseMove(FreeCameraView camera, int x, int y);
void updateFreeCamera(FreeCameraView camera, float dt);
D3D12_RESOURCE_DESC bufferDesc(uint64_t size, D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE);
D3D12_HEAP_PROPERTIES heapProps(D3D12_HEAP_TYPE type);
Microsoft::WRL::ComPtr<IDXGISwapChain3> createSwapChain(
    IDXGIFactory4* factory, ID3D12CommandQueue* queue, HWND hwnd,
    UINT frameCount, UINT width, UINT height);

template<class Buffer>
Buffer createBuffer(ID3D12Device* device, uint64_t size, D3D12_HEAP_TYPE heapType,
    D3D12_RESOURCE_STATES initialState, D3D12_RESOURCE_FLAGS flags)
{
    Buffer b;
    b.size = std::max<uint64_t>(size, 1);
    b.heapType = heapType;
    D3D12_RESOURCE_DESC desc = bufferDesc(b.size, flags);
    D3D12_HEAP_PROPERTIES hp = heapProps(heapType);
    throwIfFailed(device->CreateCommittedResource(&hp, D3D12_HEAP_FLAG_NONE,
        &desc, initialState, nullptr, IID_PPV_ARGS(&b.resource)), "CreateCommittedResource(buffer)");
    D3D12_HEAP_PROPERTIES actualHeap = {};
    D3D12_HEAP_FLAGS actualFlags = D3D12_HEAP_FLAG_NONE;
    throwIfFailed(b.resource->GetHeapProperties(&actualHeap, &actualFlags), "GetHeapProperties(buffer)");
    if (actualHeap.Type != heapType)
        throw std::runtime_error("D3D12 buffer heap type does not match the requested policy.");
    return b;
}
}
}
