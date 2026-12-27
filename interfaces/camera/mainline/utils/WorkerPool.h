/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace aidl::android::hardware::camera::mainline {

// Runs the chunks of one job at a time on a few persistent threads. Chunks are
// handed out one by one, so that slower cores simply take fewer of them.
class WorkerPool {
  public:
    // `threads` includes the calling thread; 0 picks a number for this CPU.
    explicit WorkerPool(int threads = 0);
    ~WorkerPool();
    WorkerPool(const WorkerPool&) = delete;
    WorkerPool& operator=(const WorkerPool&) = delete;

    // Calls `work(chunk)` for every chunk in [0, chunks) and returns when all
    // are done. Only one thread may call this.
    void Run(int chunks, const std::function<void(int)>& work);

    int threads() const { return static_cast<int>(workers_.size()) + 1; }

  private:
    void Loop();
    void Drain(const std::function<void(int)>& work, int chunks);

    std::mutex lock_;
    std::condition_variable start_;
    std::condition_variable done_;
    uint64_t job_ = 0;
    int active_ = 0;
    bool stopping_ = false;
    const std::function<void(int)>* work_ = nullptr;
    int chunks_ = 0;
    std::atomic<int> next_ = 0;
    std::vector<std::thread> workers_;
};

}  // namespace aidl::android::hardware::camera::mainline
