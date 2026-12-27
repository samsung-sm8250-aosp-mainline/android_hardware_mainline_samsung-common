/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "utils/WorkerPool.h"

#include <algorithm>

namespace aidl::android::hardware::camera::mainline {

namespace {

// More threads than this mostly wait for memory, and take the CPU away from
// the camera app.
constexpr int kMaxThreads = 6;

}  // namespace

WorkerPool::WorkerPool(int threads) {
    if (threads <= 0) {
        threads = std::clamp(static_cast<int>(std::thread::hardware_concurrency()), 1, kMaxThreads);
    }
    for (int i = 1; i < threads; ++i) workers_.emplace_back([this] { Loop(); });
}

WorkerPool::~WorkerPool() {
    {
        std::lock_guard<std::mutex> lock(lock_);
        stopping_ = true;
    }
    start_.notify_all();
    for (auto& worker : workers_) worker.join();
}

void WorkerPool::Run(int chunks, const std::function<void(int)>& work) {
    if (chunks <= 1 || workers_.empty()) {
        for (int chunk = 0; chunk < chunks; ++chunk) work(chunk);
        return;
    }
    {
        std::lock_guard<std::mutex> lock(lock_);
        work_ = &work;
        chunks_ = chunks;
        next_ = 0;
        ++job_;
    }
    start_.notify_all();
    Drain(work, chunks);
    // Every chunk is taken: wait for those still being worked on, but not for
    // threads that did not wake up in time to take any.
    std::unique_lock<std::mutex> lock(lock_);
    work_ = nullptr;
    done_.wait(lock, [this] { return active_ == 0; });
}

void WorkerPool::Drain(const std::function<void(int)>& work, int chunks) {
    for (int chunk = next_++; chunk < chunks; chunk = next_++) work(chunk);
}

void WorkerPool::Loop() {
    uint64_t seen = 0;
    while (true) {
        const std::function<void(int)>* work;
        int chunks;
        {
            std::unique_lock<std::mutex> lock(lock_);
            start_.wait(lock, [&] { return stopping_ || (work_ != nullptr && job_ != seen); });
            if (stopping_) return;
            seen = job_;
            ++active_;
            work = work_;
            chunks = chunks_;
        }
        Drain(*work, chunks);
        {
            std::lock_guard<std::mutex> lock(lock_);
            if (--active_ == 0) done_.notify_one();
        }
    }
}

}  // namespace aidl::android::hardware::camera::mainline
