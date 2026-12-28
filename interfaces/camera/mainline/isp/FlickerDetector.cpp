/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Isp"

#include "isp/FlickerDetector.h"

#include <cmath>
#include <numbers>
#include <utility>

#include <android-base/logging.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

// Periods that a frame has to show, for the bands to differ from the scene.
constexpr double kMinPeriods = 1.8;
// Frames to look at before deciding, and share of the bands that has to move the
// way it should.
constexpr int kFrames = 20;
constexpr double kCoherence = 0.7;
// Strength of the bands, relative to the brightness, that matters.
constexpr double kMinStrength = 0.002;
// Bands that move by less than this share of their period between two frames
// can not be told from the scene.
constexpr double kMinShift = 0.12;
// What is too dark for a ratio.
constexpr float kMinLight = 0.002f;

std::complex<double> Wave(double turns) {
    return std::polar(1.0, 2.0 * std::numbers::pi * turns);
}

}  // namespace

void FlickerDetector::Update(const std::vector<float>& rows, int64_t timestamp_ns,
                             double readout_ns) {
    if (frequency_ != kDefaultHz) return;
    const size_t count = rows.size();
    const double periods = readout_ns * 1e-9 * kOtherHz;
    if (periods < kMinPeriods || count < 32) return;
    const std::vector<float> before = std::exchange(previous_, rows);
    const int64_t elapsed_ns = timestamp_ns - std::exchange(previous_ns_, timestamp_ns);
    if (before.size() != count || elapsed_ns <= 0) return;
    const double shift = std::remainder(static_cast<double>(elapsed_ns) * 1e-9 * kOtherHz, 1.0);
    if (std::abs(shift) < kMinShift) return;

    // Whole periods only, for which the mean and the slope hardly matter.
    const double used = std::floor(periods) / periods * static_cast<double>(count);
    std::vector<double> change;
    double mean = 0.0;
    for (size_t i = 0; i < static_cast<size_t>(used); ++i) {
        if (rows[i] < kMinLight || before[i] < kMinLight) return;
        change.push_back(std::log(rows[i] / before[i]));
        mean += change.back();
    }
    const double size = static_cast<double>(change.size());
    mean /= size;
    double slope = 0.0;
    double squares = 0.0;
    for (size_t i = 0; i < change.size(); ++i) {
        const double x = static_cast<double>(i) - (size - 1.0) / 2.0;
        slope += x * change[i];
        squares += x * x;
    }
    slope /= squares;
    const double start =
            static_cast<double>(timestamp_ns % 1'000'000'000) * 1e-9 - readout_ns * 1e-9;
    std::complex<double> sum = 0.0;
    for (size_t i = 0; i < change.size(); ++i) {
        const double x = static_cast<double>(i) - (size - 1.0) / 2.0;
        const double at =
                start + readout_ns * 1e-9 * static_cast<double>(i) / static_cast<double>(count);
        // In step with the wave, whichever frame it is.
        sum += (change[i] - mean - slope * x) * Wave(-at * kOtherHz);
    }
    // The difference of two waves; what one of them would be.
    sum *= 2.0 / size / (1.0 - Wave(-shift));
    sum_ += sum;
    power_ += std::norm(sum);
    if (++frames_ < kFrames) return;
    const double coherence = std::norm(sum_) / (power_ * frames_);
    const double strength = std::abs(sum_) / frames_;
    LOG(DEBUG) << "light at " << kOtherHz << " Hz: strength " << strength << ", coherence "
               << coherence;
    if (coherence > kCoherence && strength > kMinStrength) {
        LOG(INFO) << "light flickers at " << kOtherHz << " Hz";
        frequency_ = kOtherHz;
    }
    sum_ = 0.0;
    power_ = 0.0;
    frames_ = 0;
}

}  // namespace aidl::android::hardware::camera::mainline
