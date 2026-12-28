/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <string>

namespace aidl::android::hardware::camera::mainline {

// Keeps the GPU at its highest clock while the camera needs it. Left alone it
// slows down as soon as it waits for the next frame, and then takes longer than
// there is time for one. Thermal limits still apply.
class GpuClock {
  public:
    // `directory` of the GPU in /sys/class/devfreq; empty: do nothing.
    explicit GpuClock(std::string directory) : directory_(std::move(directory)) {}
    ~GpuClock() { Restore(); }
    GpuClock(const GpuClock&) = delete;
    GpuClock& operator=(const GpuClock&) = delete;

    void Raise();
    void Restore();

  private:
    const std::string directory_;
    bool raised_ = false;
};

}  // namespace aidl::android::hardware::camera::mainline
