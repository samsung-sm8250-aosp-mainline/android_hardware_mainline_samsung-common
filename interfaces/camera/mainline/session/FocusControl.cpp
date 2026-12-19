/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Focus"

#include "session/FocusControl.h"

#include <linux/videodev2.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include <android-base/logging.h>
#include <system/camera_metadata.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

// Minimum relative peak over the scan minimum to treat contrast AF as locked.
constexpr double kPeakRatio = 1.04;
// Relative sharpness change in continuous AF that triggers a re-scan.
constexpr double kBlurDropRatio = 0.72;
constexpr double kSharpJumpRatio = 1.45;

}  // namespace

void FocusControl::Start() {
    state_ = State::kIdle;
    settle_frames_ = 0;
    scan_positions_.clear();
    scan_index_ = 0;
    active_scan_ = false;
    initial_scan_done_ = false;
    trigger_locked_ = false;
    focused_ = false;
    locked_sharpness_ = 0.0;
    cooldown_frames_ = 0;
    blur_frames_ = 0;
    af_state_ = ANDROID_CONTROL_AF_STATE_INACTIVE;
    lens_state_ = ANDROID_LENS_STATE_STATIONARY;
    range_.reset();

    if (lens_ == nullptr) return;
    range_ = lens_->GetControlRange(V4L2_CID_FOCUS_ABSOLUTE);
    if (!range_.has_value() || range_->maximum <= range_->minimum) {
        range_.reset();
        return;
    }
    position_ = Quantize(lens_->GetControl(V4L2_CID_FOCUS_ABSOLUTE).value_or(range_->default_value));
    LOG(DEBUG) << "AF: range [" << range_->minimum << ", " << range_->maximum << "] step "
               << range_->step << ", pos " << position_;
}

bool FocusControl::ContinuousMode() const {
    return mode_ == ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE ||
           mode_ == ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO;
}

int32_t FocusControl::Quantize(int32_t value) const {
    if (!range_.has_value()) return value;
    const int32_t clamped = std::clamp(value, range_->minimum, range_->maximum);
    const int32_t step = std::max(range_->step, 1);
    const int32_t snapped = range_->minimum + ((clamped - range_->minimum + step / 2) / step) * step;
    return std::clamp(snapped, range_->minimum, range_->maximum);
}

std::vector<int32_t> FocusControl::BuildSweep(int32_t lo, int32_t hi, int steps) const {
    std::vector<int32_t> positions;
    lo = Quantize(lo);
    hi = Quantize(hi);
    if (lo > hi) std::swap(lo, hi);
    const int count = std::max(steps, 1);
    for (int i = 0; i <= count; ++i) {
        const int32_t pos =
                Quantize(lo + static_cast<int32_t>(static_cast<int64_t>(hi - lo) * i / count));
        if (positions.empty() || positions.back() != pos) positions.push_back(pos);
    }
    return positions;
}

void FocusControl::MoveTo(int32_t pos) {
    pos = Quantize(pos);
    if (lens_ != nullptr && pos != position_) {
        if (lens_->SetControl(V4L2_CID_FOCUS_ABSOLUTE, pos)) position_ = pos;
    } else {
        position_ = pos;
    }
}

void FocusControl::BeginScan(bool active) {
    if (!range_.has_value()) return;
    scan_positions_ = BuildSweep(range_->minimum, range_->maximum, kCoarseSteps);
    if (scan_positions_.empty()) return;

    state_ = State::kCoarse;
    active_scan_ = active;
    trigger_locked_ = false;
    scan_index_ = 1;
    best_pos_ = scan_positions_[0];
    best_score_ = -1.0;
    min_score_ = std::numeric_limits<double>::max();
    MoveTo(scan_positions_[0]);
    settle_frames_ = kSettleFrames;
    af_state_ = active ? ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN
                       : ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN;
    lens_state_ = ANDROID_LENS_STATE_MOVING;
}

void FocusControl::BeginFineScan() {
    const int32_t coarse_span =
            std::max<int32_t>((range_->maximum - range_->minimum) / kCoarseSteps * 2 / 3, 1);
    const int32_t lo = std::max(range_->minimum, best_pos_ - coarse_span);
    const int32_t hi = std::min(range_->maximum, best_pos_ + coarse_span);
    scan_positions_ = BuildSweep(lo, hi, kFineSteps);
    if (scan_positions_.size() <= 1) {
        FinishScan();
        return;
    }
    state_ = State::kFine;
    scan_index_ = 1;
    best_score_ = -1.0;
    min_score_ = std::numeric_limits<double>::max();
    MoveTo(scan_positions_[0]);
    settle_frames_ = kSettleFrames;
}

void FocusControl::LockResult() {
    state_ = State::kIdle;
    lens_state_ = ANDROID_LENS_STATE_STATIONARY;
    cooldown_frames_ = kRescanCooldownFrames;
    blur_frames_ = 0;
    if (active_scan_) {
        trigger_locked_ = true;
        af_state_ = focused_ ? ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED
                             : ANDROID_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
    } else if (ContinuousMode()) {
        af_state_ = focused_ ? ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED
                             : ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED;
    } else {
        af_state_ = ANDROID_CONTROL_AF_STATE_INACTIVE;
    }
}

void FocusControl::FinishScan() {
    focused_ = best_score_ > min_score_ * kPeakRatio || min_score_ <= 0.0;
    LOG(INFO) << "AF: scan done focused=" << focused_ << " best_pos=" << best_pos_
              << " best=" << best_score_ << " min=" << min_score_;
    locked_sharpness_ = std::max(best_score_, 0.0);
    if (best_pos_ != position_) {
        MoveTo(best_pos_);
        state_ = State::kSettling;
        settle_frames_ = kSettleFrames;
        lens_state_ = ANDROID_LENS_STATE_MOVING;
        return;
    }
    LockResult();
}

void FocusControl::Prepare(const RequestSettings& settings) {
    if (!range_.has_value()) {
        af_state_ = ANDROID_CONTROL_AF_STATE_INACTIVE;
        lens_state_ = ANDROID_LENS_STATE_STATIONARY;
        return;
    }

    const uint8_t prev_mode = mode_;
    mode_ = settings.af_mode;
    const bool region_changed = settings.af_region != af_region_;
    af_region_ = settings.af_region;
    if (mode_ == ANDROID_CONTROL_AF_MODE_OFF) {
        state_ = State::kIdle;
        trigger_locked_ = false;
        af_state_ = ANDROID_CONTROL_AF_STATE_INACTIVE;
        lens_state_ = ANDROID_LENS_STATE_STATIONARY;
        return;
    }

    if (mode_ != prev_mode) {
        state_ = State::kIdle;
        trigger_locked_ = false;
        if (mode_ == ANDROID_CONTROL_AF_MODE_AUTO) {
            af_state_ = ANDROID_CONTROL_AF_STATE_INACTIVE;
            lens_state_ = ANDROID_LENS_STATE_STATIONARY;
        }
    }

    const bool region_set = af_region_ != std::array<float, 4>{0.0f, 0.0f, 0.0f, 0.0f};
    if (region_changed && region_set && state_ == State::kIdle && !trigger_locked_ &&
        (ContinuousMode() || mode_ == ANDROID_CONTROL_AF_MODE_AUTO)) {
        // Touch-to-focus rescans even without a trigger or prior scan.
        initial_scan_done_ = true;
        BeginScan(/*active=*/mode_ == ANDROID_CONTROL_AF_MODE_AUTO);
    }

    if (ContinuousMode() && !initial_scan_done_ && state_ == State::kIdle && !trigger_locked_) {
        initial_scan_done_ = true;
        BeginScan(/*active=*/false);
    }

    switch (settings.af_trigger) {
        case ANDROID_CONTROL_AF_TRIGGER_START:
            if (mode_ == ANDROID_CONTROL_AF_MODE_AUTO) {
                BeginScan(/*active=*/true);
            } else if (ContinuousMode()) {
                if (state_ != State::kIdle) {
                    active_scan_ = true;
                    af_state_ = ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN;
                } else {
                    trigger_locked_ = true;
                    af_state_ = ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED;
                    lens_state_ = ANDROID_LENS_STATE_STATIONARY;
                }
            }
            break;
        case ANDROID_CONTROL_AF_TRIGGER_CANCEL:
            trigger_locked_ = false;
            if (mode_ == ANDROID_CONTROL_AF_MODE_AUTO) {
                state_ = State::kIdle;
                af_state_ = ANDROID_CONTROL_AF_STATE_INACTIVE;
                lens_state_ = ANDROID_LENS_STATE_STATIONARY;
            } else if (ContinuousMode()) {
                active_scan_ = false;
                if (state_ != State::kIdle) {
                    af_state_ = ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN;
                } else {
                    af_state_ = ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED;
                    cooldown_frames_ = kRescanCooldownFrames;
                }
            }
            break;
        default:
            break;
    }
}

void FocusControl::Update(double sharpness) {
    if (!range_.has_value() || mode_ == ANDROID_CONTROL_AF_MODE_OFF) return;

    if (state_ == State::kIdle) {
        if (!ContinuousMode() || trigger_locked_) return;
        if (cooldown_frames_ > 0) {
            --cooldown_frames_;
            return;
        }
        if (locked_sharpness_ > 0.0) {
            const bool changed = sharpness < locked_sharpness_ * kBlurDropRatio ||
                                 sharpness > locked_sharpness_ * kSharpJumpRatio;
            if (changed) {
                if (++blur_frames_ >= kBlurConfirmFrames) BeginScan(/*active=*/false);
            } else {
                blur_frames_ = 0;
            }
        }
        return;
    }

    if (settle_frames_ > 0) {
        --settle_frames_;
        return;
    }

    if (state_ == State::kSettling) {
        if (sharpness > locked_sharpness_) locked_sharpness_ = sharpness;
        LockResult();
        return;
    }

    min_score_ = std::min(min_score_, sharpness);
    if (sharpness > best_score_) {
        best_score_ = sharpness;
        best_pos_ = position_;
    }

    if (scan_index_ < scan_positions_.size()) {
        MoveTo(scan_positions_[scan_index_++]);
        settle_frames_ = kSettleFrames;
        return;
    }

    if (state_ == State::kCoarse) {
        BeginFineScan();
        return;
    }
    FinishScan();
}

double FocusControl::MeasureSharpness(const I420Image& image) {
    return MeasureSharpnessWindow(image, 0.25f, 0.25f, 0.75f, 0.75f);
}

double FocusControl::MeasureSharpnessInRegion(const I420Image& image) const {
    if (af_region_[2] <= af_region_[0] || af_region_[3] <= af_region_[1])
        return MeasureSharpness(image);
    return MeasureSharpnessWindow(image, af_region_[0], af_region_[1], af_region_[2],
                                  af_region_[3]);
}

double FocusControl::MeasureSharpnessWindow(const I420Image& image, float fx0, float fy0,
                                            float fx1, float fy1) {
    const int width = image.width();
    const int height = image.height();
    const uint8_t* y = image.y();
    if (y == nullptr || width < 4 || height < 4) return 0.0;

    const int stride = image.y_stride();
    const int x0 = std::clamp(static_cast<int>(fx0 * width), 0, width - 3);
    const int x1 = std::clamp(static_cast<int>(fx1 * width), x0 + 2, width - 2);
    const int y0 = std::clamp(static_cast<int>(fy0 * height), 0, height - 3);
    const int y1 = std::clamp(static_cast<int>(fy1 * height), y0 + 2, height - 2);
    const int step = width >= 640 ? 4 : 2;

    double grad_sum = 0.0;
    double luma_sum = 0.0;
    uint64_t count = 0;
    for (int row = y0; row + 2 <= y1 && row + 2 < height; row += step) {
        const uint8_t* cur = y + static_cast<size_t>(row) * stride;
        const uint8_t* down = y + static_cast<size_t>(row + 2) * stride;
        for (int col = x0; col + 2 <= x1 && col + 2 < width; col += step) {
            const double dx = static_cast<double>(cur[col + 2]) - cur[col];
            const double dy = static_cast<double>(down[col]) - cur[col];
            grad_sum += dx * dx + dy * dy;
            luma_sum += cur[col];
            ++count;
        }
    }
    if (count == 0) return 0.0;
    const double mean = luma_sum / static_cast<double>(count);
    return (grad_sum / static_cast<double>(count)) / std::max(mean * mean, 16.0);
}

}  // namespace aidl::android::hardware::camera::mainline
