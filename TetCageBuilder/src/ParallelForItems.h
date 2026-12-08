// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// Private static-builder scheduler shared by deformation and optimization.
// The calling thread also processes items. Worker failures stop new work;
// launched workers finish and join before the captured exception is rethrown.
#include <algorithm>
#include <atomic>
#include <cstddef>
#include <exception>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace tetcage_app
{
namespace detail
{
inline unsigned int appWorkerCount(int requestedThreadCount, std::size_t itemCount)
{
    if (requestedThreadCount < 0)
    {
        throw std::runtime_error("Thread count must be non-negative. Use 0 for automatic thread count.");
    }
    if (itemCount <= 1u)
    {
        return 1u;
    }

    unsigned int requested = 0u;
    if (requestedThreadCount == 0)
    {
        requested = std::thread::hardware_concurrency();
        if (requested == 0u)
        {
            requested = 1u;
        }
    }
    else
    {
        requested = static_cast<unsigned int>(requestedThreadCount);
    }

    return static_cast<unsigned int>(
        std::max<std::size_t>(1u, std::min<std::size_t>(requested, itemCount)));
}

template <typename ItemFunc>
void parallelForItems(std::size_t itemCount, int requestedThreadCount, const ItemFunc& itemFunc)
{
    if (itemCount == 0u)
    {
        return;
    }

    const unsigned int threadCount = appWorkerCount(requestedThreadCount, itemCount);
    if (threadCount <= 1u)
    {
        for (std::size_t i = 0; i < itemCount; ++i)
        {
            itemFunc(i);
        }
        return;
    }

    std::atomic<std::size_t> nextIndex(0u);
    std::exception_ptr firstException;
    std::mutex exceptionMutex;

    auto worker = [&]()
    {
        for (;;)
        {
            const std::size_t index = nextIndex.fetch_add(1u, std::memory_order_relaxed);
            if (index >= itemCount)
            {
                break;
            }

            try
            {
                itemFunc(index);
            }
            catch (...)
            {
                {
                    std::lock_guard<std::mutex> lock(exceptionMutex);
                    if (!firstException)
                    {
                        firstException = std::current_exception();
                    }
                }
                nextIndex.store(itemCount, std::memory_order_relaxed);
                break;
            }
        }
    };

    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(threadCount - 1u));
    try
    {
        for (unsigned int i = 1u; i < threadCount; ++i)
            workers.emplace_back(worker);
    }
    catch (...)
    {
        nextIndex.store(itemCount, std::memory_order_relaxed);
        for (std::thread& thread : workers) thread.join();
        throw;
    }

    worker();

    for (std::thread& t : workers)
    {
        if (t.joinable())
        {
            t.join();
        }
    }

    if (firstException)
    {
        std::rethrow_exception(firstException);
    }
}
} // namespace detail
} // namespace tetcage_app
