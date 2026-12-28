/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <complex>
#include <cstdint>
#include <vector>

namespace aidl::android::hardware::camera::mainline {

// Finds out how often mains powered light flickers: 120 times per second, or
// 100. A sensor reads its rows one after the other, so each shows another moment
// of it, unless the exposure takes a multiple of its period.
//
// With exposures for 120 Hz, light that flickers at 100 Hz leaves bands which
// move from frame to frame, by an amount that only depends on the time in
// between. Nothing else in a scene does that.
class FlickerDetector {
  public:
    static constexpr double kDefaultHz = 120.0;
    static constexpr double kOtherHz = 100.0;

    // The brightness of the rows of a frame, evenly spaced over `readout_ns`,
    // which ended at `timestamp_ns`.
    void Update(const std::vector<float>& rows, int64_t timestamp_ns, double readout_ns);
    // What came before is not comparable with the next frames.
    void Reset() { previous_.clear(); }
    double frequency() const { return frequency_; }

  private:
    double frequency_ = kDefaultHz;
    std::vector<float> previous_;
    int64_t previous_ns_ = 0;
    // Of the bands, relative to a wave of kOtherHz since the start of time.
    std::complex<double> sum_ = 0.0;
    double power_ = 0.0;
    int frames_ = 0;
};

}  // namespace aidl::android::hardware::camera::mainline
