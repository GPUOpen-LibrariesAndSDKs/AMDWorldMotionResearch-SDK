// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// Shared Windows DXR camera movement and resource descriptors. Camera views borrow sample state; buffer/swap-chain helpers preserve creation order and heap validation.

#include "DxrUtilities.h"
#include <algorithm>
#include <cmath>
#include <iostream>

namespace sample_utilities
{
namespace dxr
{
namespace SampleMath = sample_utilities::math;
using SampleMath::Vec3;
void initializeFreeCameraFromFit(FreeCameraView camera)
{
    const float dist = std::max(0.1f, camera.m_cameraOrbitDistance);
    camera.m_cameraPosition = { camera.m_cameraTarget.x, camera.m_cameraTarget.y + dist * 0.35f, camera.m_cameraTarget.z + dist };
    const Vec3 f = SampleMath::normalize(camera.m_cameraTarget - camera.m_cameraPosition);
    camera.m_cameraPitch = std::asin(std::max(-0.99f, std::min(0.99f, f.y)));
    camera.m_cameraYaw = std::atan2(f.x, f.z);
    camera.m_cameraMoveSpeed = std::max(0.25f, dist * 0.75f);
    std::cout << "Free camera: right mouse drag looks around; W/S move forward/back; A/Y move left/right; Space or P pauses animation.\n";
}

DirectX::XMVECTOR cameraForwardVector(float pitch, float yaw)
{
    const float cp = std::cos(pitch);
    return DirectX::XMVector3Normalize(DirectX::XMVectorSet(
        cp * std::sin(yaw),
        std::sin(pitch),
        cp * std::cos(yaw),
        0.0f));
}

DirectX::XMVECTOR cameraRightVector(float pitch, float yaw)
{
    const DirectX::XMVECTOR up = DirectX::XMVectorSet(0.0f, 1.0f, 0.0f, 0.0f);
    return DirectX::XMVector3Normalize(DirectX::XMVector3Cross(cameraForwardVector(pitch, yaw), up));
}

void setKeyState(FreeCameraView camera, WPARAM key, bool down)
{
    switch (key)
    {
    case 'W': camera.m_moveForward = down; break;
    case 'S': camera.m_moveBackward = down; break;
    case 'A': camera.m_moveLeft = down; break;
    case 'Y':
    case 'D': camera.m_moveRight = down; break;
    default: break;
    }
}

void beginMouseLook(FreeCameraView camera, int x, int y)
{
    camera.m_mouseLook = true;
    camera.m_lastMouse = { x, y };
}

void endMouseLook(FreeCameraView camera)
{
    camera.m_mouseLook = false;
}

void mouseMove(FreeCameraView camera, int x, int y)
{
    if (!camera.m_mouseLook) return;
    const int dx = x - camera.m_lastMouse.x;
    const int dy = y - camera.m_lastMouse.y;
    camera.m_lastMouse = { x, y };

    constexpr float MouseSensitivity = 0.0030f;
    constexpr float PitchLimit = 1.50f;
    camera.m_cameraYaw += static_cast<float>(dx) * MouseSensitivity;
    camera.m_cameraPitch -= static_cast<float>(dy) * MouseSensitivity;
    camera.m_cameraPitch = std::max(-PitchLimit, std::min(PitchLimit, camera.m_cameraPitch));
}

void updateFreeCamera(FreeCameraView camera, float dt)
{
    DirectX::XMVECTOR move = DirectX::XMVectorZero();
    const DirectX::XMVECTOR forward = cameraForwardVector(camera.m_cameraPitch, camera.m_cameraYaw);
    const DirectX::XMVECTOR right = cameraRightVector(camera.m_cameraPitch, camera.m_cameraYaw);

    if (camera.m_moveForward) move = DirectX::XMVectorAdd(move, forward);
    if (camera.m_moveBackward) move = DirectX::XMVectorSubtract(move, forward);
    if (camera.m_moveRight) move = DirectX::XMVectorAdd(move, right);
    if (camera.m_moveLeft) move = DirectX::XMVectorSubtract(move, right);

    const float lenSq = DirectX::XMVectorGetX(DirectX::XMVector3LengthSq(move));
    if (lenSq <= 1.0e-8f) return;

    move = DirectX::XMVector3Normalize(move);
    float speed = camera.m_cameraMoveSpeed;
    if ((GetAsyncKeyState(VK_SHIFT) & 0x8000) != 0) speed *= 3.0f;
    if ((GetAsyncKeyState(VK_CONTROL) & 0x8000) != 0) speed *= 0.25f;

    DirectX::XMVECTOR pos = DirectX::XMVectorSet(camera.m_cameraPosition.x, camera.m_cameraPosition.y, camera.m_cameraPosition.z, 1.0f);
    pos = DirectX::XMVectorAdd(pos, DirectX::XMVectorScale(move, speed * std::max(0.0f, dt)));
    DirectX::XMFLOAT4 stored = {};
    DirectX::XMStoreFloat4(&stored, pos);
    camera.m_cameraPosition = { stored.x, stored.y, stored.z };
}

D3D12_RESOURCE_DESC bufferDesc(uint64_t size, D3D12_RESOURCE_FLAGS flags)
{
    D3D12_RESOURCE_DESC d = {};
    d.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    d.Alignment = 0;
    d.Width = size;
    d.Height = 1;
    d.DepthOrArraySize = 1;
    d.MipLevels = 1;
    d.Format = DXGI_FORMAT_UNKNOWN;
    d.SampleDesc.Count = 1;
    d.SampleDesc.Quality = 0;
    d.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    d.Flags = flags;
    return d;
}

D3D12_HEAP_PROPERTIES heapProps(D3D12_HEAP_TYPE type)
{
    D3D12_HEAP_PROPERTIES p = {};
    p.Type = type;
    p.CPUPageProperty = D3D12_CPU_PAGE_PROPERTY_UNKNOWN;
    p.MemoryPoolPreference = D3D12_MEMORY_POOL_UNKNOWN;
    p.CreationNodeMask = 1;
    p.VisibleNodeMask = 1;
    return p;
}

Microsoft::WRL::ComPtr<IDXGISwapChain3> createSwapChain(
    IDXGIFactory4* factory, ID3D12CommandQueue* queue, HWND hwnd,
    UINT frameCount, UINT width, UINT height)
{
    DXGI_SWAP_CHAIN_DESC1 sc = {};
    sc.BufferCount = frameCount;
    sc.Width = width;
    sc.Height = height;
    sc.Format = DXGI_FORMAT_R8G8B8A8_UNORM;
    sc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
    sc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    sc.SampleDesc.Count = 1;
    Microsoft::WRL::ComPtr<IDXGISwapChain1> swap1;
    Microsoft::WRL::ComPtr<IDXGISwapChain3> result;
    throwIfFailed(factory->CreateSwapChainForHwnd(queue, hwnd, &sc, nullptr, nullptr, &swap1), "CreateSwapChainForHwnd");
    throwIfFailed(swap1.As(&result), "Query IDXGISwapChain3");
    return result;
}
}
}
