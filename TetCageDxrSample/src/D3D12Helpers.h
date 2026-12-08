// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Declares the sample's low-level D3D12 utility functions and COM aliases. These
// helpers intentionally stay thin: they do not know about tet cages, mini-meshes,
// or playback, and can be read as generic D3D12 setup/support code.
// -----------------------------------------------------------------------------

#include <Windows.h>
#include <d3d12.h>
#include <wrl/client.h>

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>

namespace tetdxr
{
    using Microsoft::WRL::ComPtr;

    inline void throwIfFailed(HRESULT hr, const char* message)
    {
        if (FAILED(hr))
        {
            throw std::runtime_error(std::string(message) + " HRESULT=0x" + std::to_string(static_cast<unsigned long>(hr)));
        }
    }

    inline uint64_t alignTo(uint64_t value, uint64_t alignment)
    {
        return (value + alignment - 1u) & ~(alignment - 1u);
    }

    D3D12_HEAP_PROPERTIES heapProperties(D3D12_HEAP_TYPE type);
    D3D12_RESOURCE_DESC bufferDesc(uint64_t size, D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE);
    D3D12_RESOURCE_BARRIER transitionBarrier(ID3D12Resource* resource, D3D12_RESOURCE_STATES before, D3D12_RESOURCE_STATES after);
    D3D12_RESOURCE_BARRIER uavBarrier(ID3D12Resource* resource);

    ComPtr<ID3D12Resource> createBuffer(
        ID3D12Device* device,
        uint64_t size,
        D3D12_HEAP_TYPE heapType,
        D3D12_RESOURCE_STATES initialState,
        D3D12_RESOURCE_FLAGS flags = D3D12_RESOURCE_FLAG_NONE,
        const wchar_t* name = nullptr);

    template <typename T>
    ComPtr<ID3D12Resource> createUploadBufferWithData(ID3D12Device* device, const T* data, size_t count, const wchar_t* name = nullptr)
    {
        const uint64_t bytes = static_cast<uint64_t>(sizeof(T) * count);
        ComPtr<ID3D12Resource> resource = createBuffer(
            device,
            bytes == 0 ? 1 : bytes,
            D3D12_HEAP_TYPE_UPLOAD,
            D3D12_RESOURCE_STATE_GENERIC_READ,
            D3D12_RESOURCE_FLAG_NONE,
            name);

        if (bytes > 0)
        {
            void* mapped = nullptr;
            throwIfFailed(resource->Map(0, nullptr, &mapped), "Map upload buffer");
            std::memcpy(mapped, data, static_cast<size_t>(bytes));
            resource->Unmap(0, nullptr);
        }
        return resource;
    }

    void setObjectName(ID3D12Object* object, const wchar_t* name);
}
