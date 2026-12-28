/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <utility>
#include <vector>

#include "convert/Image.h"
#include "session/RequestSettings.h"
#include "v4l2/Controls.h"

namespace aidl::android::hardware::camera::mainline {

// Contrast-based autofocus controller driving a VCM lens sub-device via
// V4L2_CID_FOCUS_ABSOLUTE. Moves the lens through its range without stopping, a
// step with every frame or two, then in smaller steps back past where the image was
// sharpest, and goes there. In continuous AF modes, watches for changes in
// sharpness.
class FocusControl {
  public:
    // Steps through the whole range.
    static constexpr int kSweepSteps = 10;
    // Those of the second look, around the peak.
    static constexpr int kFineSteps = 3;
    // The following are for 30 fps or less; faster streams take more frames.
    // Frames after which to go on without one that shows the wanted position.
    static constexpr int kMaxWaitFrames = 5;
    static constexpr int kRescanCooldownFrames = 25;
    static constexpr int kBlurConfirmFrames = 5;
    // Before continuous AF starts a scan, or looks for changes in the scene, AE
    // has to settle. For so many frames.
    static constexpr int kMaxExposureFrames = 15;
    static constexpr int kMaxIdleExposureFrames = 30;

    explicit FocusControl(ControlDevice* lens) : lens_(lens) {}

    // Reads V4L2_CID_FOCUS_ABSOLUTE range when streaming starts.
    void Start();
    // Applies AF mode / trigger from a request before capturing.
    void Prepare(const RequestSettings& settings);
    // Feeds the normalized sharpness of the captured frame, which must not
    // depend on its brightness. `frame_timestamp_ns` is the CLOCK_MONOTONIC time
    // of the end of its readout, 0 if it shows the current position of the lens.
    // `exposure_settled` is false while AE is still adapting.
    void Update(double sharpness, int64_t frame_timestamp_ns = 0, bool exposure_settled = true);
    // The following frames are not comparable with those so far: they show
    // another field of view.
    void Rebase();
    // How long each row of the next frames is exposed, reading all takes, and the
    // time from one frame to the next, 0 when not known.
    void SetTiming(int64_t exposure_ns, int64_t readout_ns, int64_t frame_ns = 0) {
        exposure_ns_ = exposure_ns;
        readout_ns_ = readout_ns;
        frame_ns_ = frame_ns;
    }
    // The part of the field of view that is visible, as fractions: left, top,
    // right, bottom.
    void SetView(const std::array<float, 4>& view) { view_ = view; }
    // Where to measure the sharpness, also as fractions of the field of view: the
    // AF region, or the center of what is visible.
    std::array<float, 4> window() const;

    uint8_t af_state() const { return af_state_; }
    uint8_t lens_state() const { return lens_state_; }
    // False: there is nothing to focus.
    bool has_lens() const { return lens_ != nullptr; }

    // Normalized gradient energy in the central 50% of the Y plane.
    static double MeasureSharpness(const I420Image& image);
    // The same in window(), for an image of the whole field of view.
    double MeasureSharpnessInRegion(const I420Image& image) const;

  private:
    // kWait: about to start, once the exposure settled.
    // kConfirm: moved to the peak, and waiting for a frame to show it.
    enum class State { kIdle, kWait, kSweep, kFine, kConfirm };

    bool ContinuousMode() const;
    static double MeasureSharpnessWindow(const I420Image& image, float x0, float y0, float x1,
                                         float y1);
    int32_t Quantize(int32_t value) const;
    // As many frames as take the time of `count` at 30 fps, but no less.
    int Frames(int count) const;
    // Where the lens goes when there is nothing to focus on: far away.
    int32_t RestPosition() const;
    void BeginScan(bool active);
    void BeginFirstSweep();
    void BeginSweep(State state, int32_t from, int32_t to, int steps);
    void GoToPeak();
    void LockResult();
    void MoveTo(int32_t pos);
    // Where the lens was, on average, while the AF region of a frame was
    // exposed; nothing if it moved a lot meanwhile.
    std::optional<double> PositionDuring(int64_t frame_timestamp_ns) const;
    // Whether the sweep is clearly past the sharpest position.
    bool PastPeak() const;
    uint8_t PassiveState() const;

    ControlDevice* const lens_;
    std::optional<ControlRange> range_;
    int32_t position_ = 0;

    State state_ = State::kIdle;
    uint8_t mode_ = 0;
    std::array<float, 4> af_region_ = {0.0f, 0.0f, 0.0f, 0.0f};
    std::array<float, 4> view_ = {0.0f, 0.0f, 1.0f, 1.0f};
    // The region the last scan was for.
    std::array<float, 4> scan_region_ = {0.0f, 0.0f, 0.0f, 0.0f};
    uint8_t af_state_ = 0;
    uint8_t lens_state_ = 0;
    bool active_scan_ = false;
    bool initial_scan_done_ = false;
    bool trigger_locked_ = false;
    bool focused_ = false;

    // Moves of the lens, the last ones: when, and to where.
    std::deque<std::pair<int64_t, int32_t>> moves_;
    int64_t exposure_ns_ = 0;
    int64_t readout_ns_ = 0;
    int64_t frame_ns_ = 0;

    // Positions still to visit, and what was seen so far.
    std::vector<int32_t> scan_positions_;
    size_t scan_index_ = 0;
    int32_t scan_step_ = 0;
    std::vector<std::pair<double, double>> samples_;
    double min_score_ = 0.0;
    double best_score_ = 0.0;
    int wait_frames_ = 0;
    bool refined_ = false;
    // During the last scan.
    bool exposure_changed_ = false;

    int exposure_frames_ = 0;
    double locked_sharpness_ = 0.0;
    int cooldown_frames_ = 0;
    int blur_frames_ = 0;
};

}  // namespace aidl::android::hardware::camera::mainline
