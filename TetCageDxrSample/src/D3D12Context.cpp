// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Creates and owns the Direct3D 12 device, command queue, swap chain, command
// allocator/list, back buffers, and synchronization primitives used by the DXR
// sample. Higher-level rendering code gets a ready-to-use context and does not
// need to repeat boilerplate resource/fence setup.
// -----------------------------------------------------------------------------
#include "D3D12Context.h"

#include <string>
#include <vector>

namespace tetdxr
{
namespace
{
    ComPtr<IDXGIAdapter1> chooseAdapter(IDXGIFactory6* factory)
    {
        ComPtr<IDXGIAdapter1> fallback;
        for (UINT i = 0;; ++i)
        {
            ComPtr<IDXGIAdapter1> adapter;
            if (factory->EnumAdapterByGpuPreference(
                    i,
                    DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE,
                    IID_PPV_ARGS(&adapter)) == DXGI_ERROR_NOT_FOUND)
            {
                break;
            }

            DXGI_ADAPTER_DESC1 desc = {};
            adapter->GetDesc1(&desc);
            if (desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE)
            {
                continue;
            }

            ComPtr<ID3D12Device5> testDevice;
            if (SUCCEEDED(D3D12CreateDevice(adapter.Get(), D3D_FEATURE_LEVEL_12_0, IID_PPV_ARGS(&testDevice))))
            {
                D3D12_FEATURE_DATA_D3D12_OPTIONS5 options5 = {};
                if (SUCCEEDED(testDevice->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS5, &options5, sizeof(options5))) &&
                    options5.RaytracingTier >= D3D12_RAYTRACING_TIER_1_0)
                {
                    return adapter;
                }
                if (!fallback)
                {
                    fallback = adapter;
                }
            }
        }

        if (fallback)
        {
            return fallback;
        }
        throw std::runtime_error("No hardware adapter with D3D12 support was found.");
    }
}

D3D12Context::~D3D12Context() noexcept
{
    // Keep every context-owned resource alive until already-submitted work has
    // completed. Destruction must never throw, including partially initialized
    // startup-failure paths.
    if (m_commandQueue && m_fence && m_fenceEvent)
    {
        const uint64_t fenceToWaitFor = ++m_fenceValue;
        if (SUCCEEDED(m_commandQueue->Signal(m_fence.Get(), fenceToWaitFor)) &&
            m_fence->GetCompletedValue() < fenceToWaitFor &&
            SUCCEEDED(m_fence->SetEventOnCompletion(fenceToWaitFor, m_fenceEvent)))
        {
            WaitForSingleObject(m_fenceEvent, INFINITE);
        }
    }
    if (m_fenceEvent)
    {
        CloseHandle(m_fenceEvent);
        m_fenceEvent = nullptr;
    }
}

void D3D12Context::initialize(HWND hwnd, int width, int height, bool enableDebugLayer)
{
    m_width = static_cast<UINT>(width);
    m_height = static_cast<UINT>(height);
    createDevice(enableDebugLayer);
    createSwapChain(hwnd, width, height);
    createBackBufferViews();

    throwIfFailed(m_device->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&m_commandAllocator)),
        "CreateCommandAllocator");
    throwIfFailed(m_device->CreateCommandList(
        0,
        D3D12_COMMAND_LIST_TYPE_DIRECT,
        m_commandAllocator.Get(),
        nullptr,
        IID_PPV_ARGS(&m_commandList)),
        "CreateCommandList");
    throwIfFailed(m_commandList->Close(), "Close initial command list");

    throwIfFailed(m_device->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(&m_fence)), "CreateFence");
    m_fenceEvent = CreateEvent(nullptr, FALSE, FALSE, nullptr);
    if (!m_fenceEvent)
    {
        throw std::runtime_error("CreateEvent failed for D3D12 fence.");
    }
}

void D3D12Context::createDevice(bool enableDebugLayer)
{
#if defined(_DEBUG)
    if (enableDebugLayer)
    {
        ComPtr<ID3D12Debug> debug;
        if (SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(&debug))))
        {
            debug->EnableDebugLayer();
        }
    }
#else
    (void)enableDebugLayer;
#endif

    UINT factoryFlags = 0;
#if defined(_DEBUG)
    if (enableDebugLayer)
    {
        factoryFlags |= DXGI_CREATE_FACTORY_DEBUG;
    }
#endif
    throwIfFailed(CreateDXGIFactory2(factoryFlags, IID_PPV_ARGS(&m_factory)), "CreateDXGIFactory2");
    m_adapter = chooseAdapter(m_factory.Get());
    throwIfFailed(D3D12CreateDevice(m_adapter.Get(), D3D_FEATURE_LEVEL_12_0, IID_PPV_ARGS(&m_device)),
        "D3D12CreateDevice");

    D3D12_FEATURE_DATA_D3D12_OPTIONS5 options5 = {};
    throwIfFailed(m_device->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS5, &options5, sizeof(options5)),
        "CheckFeatureSupport(D3D12_OPTIONS5)");
    if (options5.RaytracingTier < D3D12_RAYTRACING_TIER_1_0)
    {
        throw std::runtime_error("The selected adapter does not expose DXR Tier 1.0.");
    }

    D3D12_COMMAND_QUEUE_DESC queueDesc = {};
    queueDesc.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
    queueDesc.Priority = D3D12_COMMAND_QUEUE_PRIORITY_NORMAL;
    queueDesc.Flags = D3D12_COMMAND_QUEUE_FLAG_NONE;
    queueDesc.NodeMask = 0;
    throwIfFailed(m_device->CreateCommandQueue(&queueDesc, IID_PPV_ARGS(&m_commandQueue)), "CreateCommandQueue");
}

void D3D12Context::createSwapChain(HWND hwnd, int width, int height)
{
    DXGI_SWAP_CHAIN_DESC1 desc = {};
    desc.Width = static_cast<UINT>(width);
    desc.Height = static_cast<UINT>(height);
    desc.Format = m_backBufferFormat;
    desc.Stereo = FALSE;
    desc.SampleDesc.Count = 1;
    desc.SampleDesc.Quality = 0;
    desc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT | DXGI_USAGE_SHADER_INPUT;
    desc.BufferCount = FrameCount;
    desc.Scaling = DXGI_SCALING_STRETCH;
    desc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
    desc.AlphaMode = DXGI_ALPHA_MODE_IGNORE;
    desc.Flags = 0;

    ComPtr<IDXGISwapChain1> swapChain1;
    throwIfFailed(m_factory->CreateSwapChainForHwnd(
        m_commandQueue.Get(), hwnd, &desc, nullptr, nullptr, &swapChain1),
        "CreateSwapChainForHwnd");
    throwIfFailed(m_factory->MakeWindowAssociation(hwnd, DXGI_MWA_NO_ALT_ENTER), "MakeWindowAssociation");
    throwIfFailed(swapChain1.As(&m_swapChain), "Query IDXGISwapChain3");
    m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
}

void D3D12Context::createBackBufferViews()
{
    D3D12_DESCRIPTOR_HEAP_DESC heapDesc = {};
    heapDesc.Type = D3D12_DESCRIPTOR_HEAP_TYPE_RTV;
    heapDesc.NumDescriptors = FrameCount;
    heapDesc.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_NONE;
    throwIfFailed(m_device->CreateDescriptorHeap(&heapDesc, IID_PPV_ARGS(&m_rtvHeap)), "CreateDescriptorHeap(RTV)");

    m_rtvDescriptorSize = m_device->GetDescriptorHandleIncrementSize(D3D12_DESCRIPTOR_HEAP_TYPE_RTV);
    D3D12_CPU_DESCRIPTOR_HANDLE handle = m_rtvHeap->GetCPUDescriptorHandleForHeapStart();
    for (UINT i = 0; i < FrameCount; ++i)
    {
        throwIfFailed(m_swapChain->GetBuffer(i, IID_PPV_ARGS(&m_backBuffers[i])), "GetBuffer(backbuffer)");
        m_device->CreateRenderTargetView(m_backBuffers[i].Get(), nullptr, handle);
        handle.ptr += m_rtvDescriptorSize;
    }
}

void D3D12Context::releaseBackBuffers()
{
    for (auto& b : m_backBuffers)
    {
        b.Reset();
    }
    m_rtvHeap.Reset();
}

void D3D12Context::beginCommands()
{
    throwIfFailed(m_commandAllocator->Reset(), "Reset command allocator");
    throwIfFailed(m_commandList->Reset(m_commandAllocator.Get(), nullptr), "Reset command list");
}

void D3D12Context::executeAndWait(const std::function<void()>& waitHeartbeat)
{
    throwIfFailed(m_commandList->Close(), "Close command list");
    ID3D12CommandList* lists[] = { m_commandList.Get() };
    m_commandQueue->ExecuteCommandLists(1, lists);
    waitForGpu(waitHeartbeat);
}

void D3D12Context::present()
{
    throwIfFailed(m_swapChain->Present(1, 0), "Present");
    m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
}

void D3D12Context::waitForGpu(const std::function<void()>& waitHeartbeat)
{
    const uint64_t fenceToWaitFor = ++m_fenceValue;
    throwIfFailed(m_commandQueue->Signal(m_fence.Get(), fenceToWaitFor), "Fence signal");
    if (m_fence->GetCompletedValue() < fenceToWaitFor)
    {
        throwIfFailed(m_fence->SetEventOnCompletion(fenceToWaitFor, m_fenceEvent), "SetEventOnCompletion");
        const auto drainSubmittedWorkByPolling = [this, fenceToWaitFor]()
        {
            // An event-handle failure must not let constructor/first-frame
            // resources unwind while the submitted command list still uses
            // them. D3D12 fences remain directly queryable without the event.
            // GetCompletedValue returns UINT64_MAX after device removal, which
            // also terminates this lifetime-preservation loop.
            while (m_fence->GetCompletedValue() < fenceToWaitFor)
            {
                Sleep(1u);
            }
        };
        if (!waitHeartbeat)
        {
            // Preserve the original blocking behavior for steady-state rendering,
            // shutdown, and ordinary interactive resize calls.
            const DWORD waitResult = WaitForSingleObject(m_fenceEvent, INFINITE);
            if (waitResult == WAIT_FAILED)
            {
                const DWORD waitError = GetLastError();
                drainSubmittedWorkByPolling();
                throw std::runtime_error(
                    "WaitForSingleObject failed while waiting for the D3D12 fence (Win32 error " +
                    std::to_string(waitError) + ").");
            }
            if (waitResult != WAIT_OBJECT_0)
            {
                drainSubmittedWorkByPolling();
                throw std::runtime_error("Unexpected D3D12 fence wait result.");
            }
        }
        else
        {
            // Startup can submit a very large BLAS or texture-upload batch. Wait
            // in short intervals so the caller can paint and dispatch Win32
            // messages without changing the fence signal/completion contract.
            constexpr DWORD HeartbeatIntervalMilliseconds = 50u;
            for (;;)
            {
                const DWORD waitResult = WaitForSingleObject(
                    m_fenceEvent, HeartbeatIntervalMilliseconds);
                if (waitResult == WAIT_OBJECT_0)
                {
                    break;
                }
                if (waitResult == WAIT_TIMEOUT)
                {
                    try
                    {
                        waitHeartbeat();
                    }
                    catch (...)
                    {
                        // A Close/Escape heartbeat intentionally throws out of
                        // startup. Drain the already-submitted GPU work before
                        // its resources can unwind and be released, then carry
                        // the original cancellation/error to the application.
                        const DWORD drainResult = WaitForSingleObject(
                            m_fenceEvent, INFINITE);
                        if (drainResult == WAIT_OBJECT_0)
                        {
                            throw;
                        }

                        const DWORD drainError = drainResult == WAIT_FAILED
                            ? GetLastError()
                            : ERROR_GEN_FAILURE;
                        // The event drain itself failed, so preserve GPU resource
                        // lifetime through direct fence polling before replacing
                        // the cancellation with the more fundamental wait error.
                        drainSubmittedWorkByPolling();
                        if (drainResult == WAIT_FAILED)
                        {
                            throw std::runtime_error(
                                "WaitForSingleObject failed while draining startup GPU work "
                                "after callback cancellation (Win32 error " +
                                std::to_string(drainError) + ").");
                        }
                        throw std::runtime_error(
                            "Unexpected fence wait result while draining startup GPU work "
                            "after callback cancellation.");
                    }
                    continue;
                }
                if (waitResult == WAIT_FAILED)
                {
                    const DWORD waitError = GetLastError();
                    drainSubmittedWorkByPolling();
                    throw std::runtime_error(
                        "WaitForSingleObject failed while waiting for the D3D12 fence (Win32 error " +
                        std::to_string(waitError) + ").");
                }
                drainSubmittedWorkByPolling();
                throw std::runtime_error("Unexpected D3D12 fence wait result.");
            }
        }
    }
}

void D3D12Context::resize(
    HWND hwnd,
    int width,
    int height,
    const std::function<void()>& waitHeartbeat)
{
    // The swap chain already owns the window handle from creation time; resizing
    // only needs the new dimensions. Keep the parameter for the public API shape.
    (void)hwnd;

    if (!m_swapChain || width <= 0 || height <= 0)
    {
        return;
    }
    waitForGpu(waitHeartbeat);
    releaseBackBuffers();
    m_width = static_cast<UINT>(width);
    m_height = static_cast<UINT>(height);
    throwIfFailed(m_swapChain->ResizeBuffers(FrameCount, m_width, m_height, m_backBufferFormat, 0), "ResizeBuffers");
    m_frameIndex = m_swapChain->GetCurrentBackBufferIndex();
    createBackBufferViews();
}

D3D12_CPU_DESCRIPTOR_HANDLE D3D12Context::currentRtv() const
{
    D3D12_CPU_DESCRIPTOR_HANDLE handle = m_rtvHeap->GetCPUDescriptorHandleForHeapStart();
    handle.ptr += static_cast<SIZE_T>(m_frameIndex) * m_rtvDescriptorSize;
    return handle;
}
}
