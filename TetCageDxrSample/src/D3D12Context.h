// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// D3D12Context is the sample's reusable graphics-device wrapper. It centralizes
// device lifetime, frame presentation, command-list reset/execute/wait helpers,
// and resize handling, while DxrRenderer focuses on acceleration structures and
// raytracing-specific resources.
// -----------------------------------------------------------------------------

#include "D3D12Helpers.h"

#include <dxgi1_6.h>
#include <d3d12.h>

#include <array>
#include <functional>

namespace tetdxr
{
    class D3D12Context
    {
    public:
        static constexpr UINT FrameCount = 2;

        ~D3D12Context() noexcept;

        void initialize(HWND hwnd, int width, int height, bool enableDebugLayer);
        void beginCommands();
        void executeAndWait(const std::function<void()>& waitHeartbeat = {});
        void present();
        void waitForGpu(const std::function<void()>& waitHeartbeat = {});
        void resize(
            HWND hwnd,
            int width,
            int height,
            const std::function<void()>& waitHeartbeat = {});

        ID3D12Device5* device() const { return m_device.Get(); }
        ID3D12GraphicsCommandList4* commandList() const { return m_commandList.Get(); }
        ID3D12CommandQueue* commandQueue() const { return m_commandQueue.Get(); }
        ID3D12Resource* currentBackBuffer() const { return m_backBuffers[m_frameIndex].Get(); }
        UINT frameIndex() const { return m_frameIndex; }
        D3D12_CPU_DESCRIPTOR_HANDLE currentRtv() const;
        DXGI_FORMAT backBufferFormat() const { return m_backBufferFormat; }

    private:
        void createDevice(bool enableDebugLayer);
        void createSwapChain(HWND hwnd, int width, int height);
        void createBackBufferViews();
        void releaseBackBuffers();

        DXGI_FORMAT m_backBufferFormat = DXGI_FORMAT_R8G8B8A8_UNORM;
        UINT m_width = 0;
        UINT m_height = 0;
        UINT m_rtvDescriptorSize = 0;
        UINT m_frameIndex = 0;
        uint64_t m_fenceValue = 0;
        HANDLE m_fenceEvent = nullptr;

        ComPtr<IDXGIFactory6> m_factory;
        ComPtr<IDXGIAdapter1> m_adapter;
        ComPtr<ID3D12Device5> m_device;
        ComPtr<ID3D12CommandQueue> m_commandQueue;
        ComPtr<IDXGISwapChain3> m_swapChain;
        ComPtr<ID3D12DescriptorHeap> m_rtvHeap;
        std::array<ComPtr<ID3D12Resource>, FrameCount> m_backBuffers;
        ComPtr<ID3D12CommandAllocator> m_commandAllocator;
        ComPtr<ID3D12GraphicsCommandList4> m_commandList;
        ComPtr<ID3D12Fence> m_fence;
    };
}
