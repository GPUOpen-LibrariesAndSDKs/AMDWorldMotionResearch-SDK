// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

// Persistent task pool used by every CPU-parallel operation in the benchmark.
//
// The total task concurrency, including the calling/render thread, never
// exceeds the logical hardware-thread count reported by
// std::thread::hardware_concurrency(). A limit of N therefore creates only
// N - 1 background threads. Individual jobs may request a lower concurrency
// limit without creating temporary threads. If the implementation cannot
// report a hardware-thread count, the safe fallback is one calling-thread
// worker and no background threads.
class PerInstanceWorkerPool
{
public:
    using Job = std::function<void(uint32_t)>;

    explicit PerInstanceWorkerPool(uint32_t maximumConcurrentTasks)
        : m_reportedHardwareThreads(reportedHardwareThreadCountOrOne())
        , m_workerCount(std::max(
              1u,
              std::min(maximumConcurrentTasks, m_reportedHardwareThreads)))
        , m_backgroundWorkerCount(m_workerCount - 1u)
    {
        if (maximumConcurrentTasks == 0u)
        {
            throw std::invalid_argument(
                "PerInstanceWorkerPool requires at least one possible task.");
        }

        m_workers.reserve(m_backgroundWorkerCount);
        try
        {
            for (uint32_t workerIndex = 0u;
                 workerIndex < m_backgroundWorkerCount;
                 ++workerIndex)
            {
                m_workers.emplace_back(
                    [this, workerIndex]() { workerMain(workerIndex); });
            }
        }
        catch (...)
        {
            stopAndJoin();
            throw;
        }
    }

    ~PerInstanceWorkerPool()
    {
        stopAndJoin();
    }

    PerInstanceWorkerPool(const PerInstanceWorkerPool&) = delete;
    PerInstanceWorkerPool& operator=(const PerInstanceWorkerPool&) = delete;

    // Maximum total task concurrency, including the calling thread.
    uint32_t workerCount() const noexcept
    {
        return m_workerCount;
    }

    uint32_t backgroundWorkerCount() const noexcept
    {
        return m_backgroundWorkerCount;
    }

    uint32_t reportedHardwareThreads() const noexcept
    {
        return m_reportedHardwareThreads;
    }

    // Execute one independent job for every item index in [0, itemCount), using
    // the pool's full hardware-capped concurrency.
    void run(uint32_t itemCount, Job job)
    {
        run(itemCount, m_workerCount, std::move(job));
    }

    // Execute one independent job for every item index in [0, itemCount), while
    // additionally respecting a per-job concurrency limit. The caller occupies
    // one active slot; no temporary worker threads are created.
    void run(
        uint32_t itemCount,
        uint32_t maximumConcurrentTasks,
        Job job)
    {
        if (itemCount == 0u)
            return;
        if (maximumConcurrentTasks == 0u)
        {
            throw std::invalid_argument(
                "PerInstanceWorkerPool::run requires nonzero concurrency.");
        }
        if (!job)
        {
            throw std::invalid_argument(
                "PerInstanceWorkerPool::run received an empty job.");
        }

        const uint32_t activeWorkerCount = std::max(
            1u,
            std::min(
                std::min(maximumConcurrentTasks, m_workerCount),
                itemCount));
        const uint32_t activeBackgroundWorkerCount = activeWorkerCount - 1u;
        const std::shared_ptr<const Job> sharedJob =
            std::make_shared<const Job>(std::move(job));

        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_stopping)
                throw std::runtime_error("PerInstanceWorkerPool is stopping.");
            if (m_jobActive)
            {
                throw std::logic_error(
                    "PerInstanceWorkerPool does not support nested jobs.");
            }

            m_job = sharedJob;
            m_itemCount = itemCount;
            m_nextItem.store(0u, std::memory_order_relaxed);
            m_cancelCurrentJob.store(false, std::memory_order_relaxed);
            m_activeBackgroundWorkerCount = activeBackgroundWorkerCount;
            m_completedBackgroundWorkers = 0u;
            m_firstException = nullptr;
            m_jobActive = true;
            if (activeBackgroundWorkerCount != 0u)
                ++m_generation;
        }

        if (activeBackgroundWorkerCount != 0u)
            m_startCondition.notify_all();

        // The render/calling thread occupies one of the reported hardware-thread
        // slots instead of creating another background worker.
        executeItems(sharedJob, itemCount);

        std::exception_ptr workerException;
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            if (activeBackgroundWorkerCount != 0u)
            {
                m_doneCondition.wait(
                    lock,
                    [this, activeBackgroundWorkerCount]()
                    {
                        return m_completedBackgroundWorkers ==
                            activeBackgroundWorkerCount;
                    });
            }

            workerException = m_firstException;
            m_job.reset();
            m_itemCount = 0u;
            m_activeBackgroundWorkerCount = 0u;
            m_jobActive = false;
        }

        if (workerException)
            std::rethrow_exception(workerException);
    }

private:
    static uint32_t reportedHardwareThreadCountOrOne() noexcept
    {
        const uint32_t reported = std::thread::hardware_concurrency();
        return reported == 0u ? 1u : reported;
    }

    void executeItems(
        const std::shared_ptr<const Job>& job,
        uint32_t itemCount) noexcept
    {
        while (!m_cancelCurrentJob.load(std::memory_order_relaxed))
        {
            const uint32_t itemIndex =
                m_nextItem.fetch_add(1u, std::memory_order_relaxed);
            if (itemIndex >= itemCount)
                break;

            try
            {
                (*job)(itemIndex);
            }
            catch (...)
            {
                {
                    std::lock_guard<std::mutex> lock(m_mutex);
                    if (!m_firstException)
                        m_firstException = std::current_exception();
                }
                m_cancelCurrentJob.store(true, std::memory_order_relaxed);
                m_nextItem.store(itemCount, std::memory_order_relaxed);
                break;
            }
        }
    }

    void workerMain(uint32_t workerIndex)
    {
        uint64_t observedGeneration = 0u;
        for (;;)
        {
            std::shared_ptr<const Job> job;
            uint32_t itemCount = 0u;
            bool participates = false;
            {
                std::unique_lock<std::mutex> lock(m_mutex);
                m_startCondition.wait(
                    lock,
                    [this, observedGeneration]()
                    {
                        return m_stopping ||
                            m_generation != observedGeneration;
                    });

                if (m_stopping)
                    return;

                observedGeneration = m_generation;
                participates = workerIndex < m_activeBackgroundWorkerCount;
                if (participates)
                {
                    job = m_job;
                    itemCount = m_itemCount;
                }
            }

            if (!participates)
                continue;

            executeItems(job, itemCount);

            {
                std::lock_guard<std::mutex> lock(m_mutex);
                ++m_completedBackgroundWorkers;
                if (m_completedBackgroundWorkers ==
                    m_activeBackgroundWorkerCount)
                {
                    m_doneCondition.notify_one();
                }
            }
        }
    }

    void stopAndJoin() noexcept
    {
        {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (!m_stopping)
            {
                m_stopping = true;
                m_cancelCurrentJob.store(true, std::memory_order_relaxed);
                ++m_generation;
            }
        }
        m_startCondition.notify_all();

        for (std::thread& worker : m_workers)
        {
            if (worker.joinable())
                worker.join();
        }
        m_workers.clear();
    }

    const uint32_t m_reportedHardwareThreads = 1u;
    const uint32_t m_workerCount = 1u;
    const uint32_t m_backgroundWorkerCount = 0u;
    std::vector<std::thread> m_workers;
    std::mutex m_mutex;
    std::condition_variable m_startCondition;
    std::condition_variable m_doneCondition;
    std::shared_ptr<const Job> m_job;
    std::exception_ptr m_firstException;
    std::atomic<uint32_t> m_nextItem{ 0u };
    std::atomic<bool> m_cancelCurrentJob{ false };
    uint64_t m_generation = 0u;
    uint32_t m_itemCount = 0u;
    uint32_t m_activeBackgroundWorkerCount = 0u;
    uint32_t m_completedBackgroundWorkers = 0u;
    bool m_jobActive = false;
    bool m_stopping = false;
};
