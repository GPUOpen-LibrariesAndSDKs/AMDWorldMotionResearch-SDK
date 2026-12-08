// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// -----------------------------------------------------------------------------
// AUDIT SOURCE GUIDE
// Implements small Direct3D 12 helper routines used throughout the renderer:
// HRESULT checking, upload/default buffer creation, resource barriers, descriptor
// creation helpers, and alignment utilities. Keeping these helpers here makes
// the renderer code easier to read and reduces duplicated D3D12 boilerplate.
// -----------------------------------------------------------------------------
#include "D3D12Helpers.h"
#include "../../utilities/DxrUtilities.h"

#include <cstring>

namespace tetdxr
{
D3D12_HEAP_PROPERTIES heapProperties(D3D12_HEAP_TYPE type)
{
    D3D12_HEAP_PROPERTIES props = {};
    props.Type = type;
    props.CPUPageProperty = D3D12_CPU_PAGE_PROPERTY_UNKNOWN;
    props.MemoryPoolPreference = D3D12_MEMORY_POOL_UNKNOWN;
    props.CreationNodeMask = 1;
    props.VisibleNodeMask = 1;
    return props;
}

D3D12_RESOURCE_DESC bufferDesc(uint64_t size, D3D12_RESOURCE_FLAGS flags)
{
    D3D12_RESOURCE_DESC desc = {};
    desc.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    desc.Alignment = 0;
    desc.Width = size;
    desc.Height = 1;
    desc.DepthOrArraySize = 1;
    desc.MipLevels = 1;
    desc.Format = DXGI_FORMAT_UNKNOWN;
    desc.SampleDesc.Count = 1;
    desc.SampleDesc.Quality = 0;
    desc.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    desc.Flags = flags;
    return desc;
}

D3D12_RESOURCE_BARRIER transitionBarrier(ID3D12Resource* resource, D3D12_RESOURCE_STATES before, D3D12_RESOURCE_STATES after)
{
    return sample_utilities::dxr::transitionBarrier(resource, before, after);
}

D3D12_RESOURCE_BARRIER uavBarrier(ID3D12Resource* resource)
{
    return sample_utilities::dxr::uavBarrier(resource);
}

ComPtr<ID3D12Resource> createBuffer(
    ID3D12Device* device,
    uint64_t size,
    D3D12_HEAP_TYPE heapType,
    D3D12_RESOURCE_STATES initialState,
    D3D12_RESOURCE_FLAGS flags,
    const wchar_t* name)
{
    const D3D12_HEAP_PROPERTIES heap = heapProperties(heapType);
    const D3D12_RESOURCE_DESC desc = bufferDesc(size, flags);
    ComPtr<ID3D12Resource> resource;
    throwIfFailed(device->CreateCommittedResource(
        &heap,
        D3D12_HEAP_FLAG_NONE,
        &desc,
        initialState,
        nullptr,
        IID_PPV_ARGS(&resource)),
        "CreateCommittedResource(buffer)");
    D3D12_HEAP_PROPERTIES actualHeap = {};
    D3D12_HEAP_FLAGS actualFlags = D3D12_HEAP_FLAG_NONE;
    throwIfFailed(
        resource->GetHeapProperties(&actualHeap, &actualFlags),
        "GetHeapProperties(buffer)");
    if (actualHeap.Type != heapType)
        throw std::runtime_error("D3D12 buffer heap type does not match the requested policy.");
    setObjectName(resource.Get(), name);
    return resource;
}

void setObjectName(ID3D12Object* object, const wchar_t* name)
{
    if (object && name && name[0] != 0)
    {
        object->SetName(name);
    }
}
}
