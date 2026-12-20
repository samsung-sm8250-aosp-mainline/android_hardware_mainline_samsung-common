/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "convert/Image.h"
#include "session/RequestSettings.h"
#include "v4l2/Controls.h"

namespace aidl::android::hardware::camera::mainline {

// Contrast-based autofocus controller driving a VCM lens sub-device via
// V4L2_CID_FOCUS_ABSOLUTE. Performs a coarse-to-fine scan across the lens
// range and watches for scene sharpness changes in continuous AF modes.
class FocusControl {
  public:
    // Frames skipped after moving the lens so the VCM settles and any
    // queued frame exposed at the previous focus position drains.
    static constexpr int kSettleFrames = 3;
    static constexpr int kCoarseSteps = 10;
    static constexpr int kFineSteps = 6;
    static constexpr int kFineSamples = 2;
    static constexpr int kRescanCooldownFrames = 45;
    static constexpr int kBlurConfirmFrames = 6;

    explicit FocusControl(ControlDevice* lens) : lens_(lens) {}

    // Reads V4L2_CID_FOCUS_ABSOLUTE range when streaming starts.
    void Start();
    // Applies AF mode / trigger from a request before capturing.
    void Prepare(const RequestSettings& settings);
    // Feeds the normalized center sharpness of the captured frame.
    // `frame_timestamp_ns` is its CLOCK_MONOTONIC time, 0 if unknown; frames
    // exposed before the lens settled are not scored.
    void Update(double sharpness, int64_t frame_timestamp_ns = 0);
    void SetFrameDurationNs(int64_t ns) { frame_duration_ns_ = ns; }
    // Hold AE/AWB still while scanning, so gain changes do not move the
    // sharpness curve. Not on the first scan, AE may not have converged.
    bool Freeze3A() const { return state_ != State::kIdle && scans_done_ > 0; }

    uint8_t af_state() const { return af_state_; }
    uint8_t lens_state() const { return lens_state_; }

    // Normalized gradient energy in the central 50% of the Y plane.
    static double MeasureSharpness(const I420Image& image);
    double MeasureSharpnessInRegion(const I420Image& image) const;

  private:
    enum class State { kIdle, kCoarse, kFine, kSettling };

    bool ContinuousMode() const;
    static double MeasureSharpnessWindow(const I420Image& image, float x0, float y0, float x1,
                                         float y1);
    int32_t Quantize(int32_t value) const;
    std::vector<int32_t> BuildSweep(int32_t lo, int32_t hi, int steps) const;
    void BeginScan(bool active);
    void BeginFineScan();
    void FinishScan();
    void LockResult();
    void MoveTo(int32_t pos);

    ControlDevice* const lens_;
    std::optional<ControlRange> range_;
    int32_t position_ = 0;

    State state_ = State::kIdle;
    uint8_t mode_ = 0;
    std::array<float, 4> af_region_ = {0.0f, 0.0f, 0.0f, 0.0f};
    uint8_t af_state_ = 0;
    uint8_t lens_state_ = 0;
    bool active_scan_ = false;
    bool initial_scan_done_ = false;
    bool trigger_locked_ = false;
    bool focused_ = false;

    int settle_frames_ = 0;
    int samples_ = 0;
    double sample_sum_ = 0.0;
    int64_t move_time_ns_ = 0;
    int64_t frame_duration_ns_ = 0;
    int scans_done_ = 0;
    double coarse_min_score_ = 0.0;
    std::vector<std::pair<int32_t, double>> fine_scores_;
    std::vector<int32_t> scan_positions_;
    size_t scan_index_ = 0;
    int32_t best_pos_ = 0;
    double best_score_ = 0.0;
    double min_score_ = 0.0;

    double locked_sharpness_ = 0.0;
    int cooldown_frames_ = 0;
    int blur_frames_ = 0;
};

}  // namespace aidl::android::hardware::camera::mainline
