/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Focus"

#include "session/FocusControl.h"

#include <linux/videodev2.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <limits>

#include <android-base/logging.h>
#include <system/camera_metadata.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

// Minimum peak over the full-range minimum to treat contrast AF as locked.
// At a range edge the peak is unproven (the curve may still be rising past
// the end stop, or noise put it there), so it needs a stronger peak.
constexpr double kPeakRatio = 1.20;
constexpr double kEdgePeakRatio = 1.45;
// Relative sharpness change in continuous AF that triggers a re-scan.
constexpr double kBlurDropRatio = 0.65;
constexpr double kSharpJumpRatio = 1.60;
// VCM settle time after a move, on top of one frame duration.
constexpr int64_t kSettleNs = 40'000'000;
// The same for moves of at most 1 / kSmallMoveDivisor of the range.
constexpr int64_t kSmallMoveSettleNs = 25'000'000;
constexpr int32_t kSmallMoveDivisor = 8;
// The coarse scan stops when two positions in a row are this much less sharp
// than the best one.
constexpr double kPastPeakRatio = 0.85;

// The sharpest position by a least squares fit through all of `scores`, which
// is less sensitive to noise than the few samples around the best one. The
// reciprocal of the sharpness is close to a parabola around the focus.
std::optional<double> FitPeak(const std::vector<std::pair<int32_t, double>>& scores) {
    if (scores.size() < 3) return std::nullopt;
    const auto [first, last] = std::minmax_element(scores.begin(), scores.end());
    const double center = (first->first + last->first) / 2.0;
    const double span = (last->first - first->first) / 2.0;
    if (span <= 0.0) return std::nullopt;

    // Weighted sums of the powers of x, and of those times y.
    double x_sums[5] = {};
    double y_sums[3] = {};
    for (const auto& [position, score] : scores) {
        if (score <= 0.0) return std::nullopt;
        const double x = (position - center) / span;
        const double weight = score * score;
        double power = weight;
        for (int i = 0; i < 5; ++i) {
            x_sums[i] += power;
            if (i < 3) y_sums[i] += power / score;
            power *= x;
        }
    }
    const auto determinant = [](const std::array<double, 3>& a, const std::array<double, 3>& b,
                                const std::array<double, 3>& c) {
        return a[0] * (b[1] * c[2] - b[2] * c[1]) - b[0] * (a[1] * c[2] - a[2] * c[1]) +
               c[0] * (a[1] * b[2] - a[2] * b[1]);
    };
    const std::array<double, 3> constant = {x_sums[0], x_sums[1], x_sums[2]};
    const std::array<double, 3> linear = {x_sums[1], x_sums[2], x_sums[3]};
    const std::array<double, 3> square = {x_sums[2], x_sums[3], x_sums[4]};
    const std::array<double, 3> values = {y_sums[0], y_sums[1], y_sums[2]};
    // Cramer's rule; the common denominator is positive and cancels out.
    const double b = determinant(constant, values, square);
    const double a = determinant(constant, linear, values);
    if (determinant(constant, linear, square) <= 0.0 || a <= 0.0) return std::nullopt;
    return center + span * std::clamp(-b / (2.0 * a), -1.0, 1.0);
}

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
    scoring_ = false;
    exposure_frames_ = 0;
    samples_ = 0;
    sample_sum_ = 0.0;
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
    const bool small = range_.has_value() &&
                       std::abs(pos - position_) <=
                               (range_->maximum - range_->minimum) / kSmallMoveDivisor;
    settle_ns_ = small ? kSmallMoveSettleNs : kSettleNs;
    if (lens_ != nullptr && pos != position_) {
        if (lens_->SetControl(V4L2_CID_FOCUS_ABSOLUTE, pos)) position_ = pos;
    } else {
        position_ = pos;
    }
    move_time_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                            std::chrono::steady_clock::now().time_since_epoch())
                            .count();
}

void FocusControl::BeginScan(bool active) {
    if (!range_.has_value()) return;
    scan_positions_ = BuildSweep(range_->minimum, range_->maximum, kCoarseSteps);
    if (scan_positions_.empty()) return;

    state_ = State::kCoarse;
    active_scan_ = active;
    scan_region_ = af_region_;
    scoring_ = false;
    exposure_frames_ = 0;
    last_score_ = 0.0;
    trigger_locked_ = false;
    scan_index_ = 1;
    best_pos_ = scan_positions_[0];
    best_score_ = -1.0;
    min_score_ = std::numeric_limits<double>::max();
    samples_ = 0;
    sample_sum_ = 0.0;
    MoveTo(scan_positions_[0]);
    settle_frames_ = kSettleFrames;
    af_state_ = active ? ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN
                       : ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN;
    lens_state_ = ANDROID_LENS_STATE_MOVING;
}

void FocusControl::BeginFineScan() {
    coarse_min_score_ = min_score_;
    const int32_t coarse_span =
            std::max<int32_t>((range_->maximum - range_->minimum) / kCoarseSteps, 1);
    const int32_t lo = std::max(range_->minimum, best_pos_ - coarse_span);
    const int32_t hi = std::min(range_->maximum, best_pos_ + coarse_span);
    scan_positions_ = BuildSweep(lo, hi, kFineSteps);
    // From the end the lens is closer to.
    if (std::abs(position_ - hi) < std::abs(position_ - lo)) {
        std::reverse(scan_positions_.begin(), scan_positions_.end());
    }
    if (scan_positions_.size() <= 1) {
        FinishScan();
        return;
    }
    state_ = State::kFine;
    scan_index_ = 1;
    best_score_ = -1.0;
    min_score_ = std::numeric_limits<double>::max();
    samples_ = 0;
    sample_sum_ = 0.0;
    fine_scores_.clear();
    MoveTo(scan_positions_[0]);
    settle_frames_ = kSettleFrames;
}

void FocusControl::LockResult() {
    state_ = State::kIdle;
    lens_state_ = ANDROID_LENS_STATE_STATIONARY;
    exposure_frames_ = 0;
    // There may be nothing to focus on: do not hunt all the time.
    cooldown_frames_ = focused_ ? kRescanCooldownFrames : 2 * kRescanCooldownFrames;
    blur_frames_ = 0;
    if (active_scan_) {
        trigger_locked_ = true;
        af_state_ = focused_ ? ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED
                             : ANDROID_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
    } else if (ContinuousMode()) {
        af_state_ = PassiveState();
    } else {
        af_state_ = ANDROID_CONTROL_AF_STATE_INACTIVE;
    }
}

uint8_t FocusControl::PassiveState() const {
    return focused_ ? ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED
                    : ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED;
}

bool FocusControl::PastPeak(double sharpness) const {
    return best_score_ >= min_score_ * kPeakRatio && sharpness < best_score_ * kPastPeakRatio &&
           last_score_ < best_score_ * kPastPeakRatio && last_score_ > 0.0 &&
           best_pos_ < position_;
}

void FocusControl::Rebase(bool rescaled) {
    if (state_ == State::kIdle) {
        // Continuous AF takes a new reference when it looks again.
        locked_sharpness_ = 0.0;
        blur_frames_ = 0;
        cooldown_frames_ = std::max(cooldown_frames_, kBlurConfirmFrames);
    } else if (rescaled) {
        BeginScan(active_scan_);
    }
}

void FocusControl::FinishScan() {
    // Including the fine step next to the end stop.
    const int32_t margin = (range_->maximum - range_->minimum) / (kCoarseSteps * kFineSteps / 2);
    const bool at_edge =
            best_pos_ <= range_->minimum + margin || best_pos_ >= range_->maximum - margin;
    const double ratio = at_edge ? kEdgePeakRatio : kPeakRatio;
    focused_ = coarse_min_score_ <= 0.0 || best_score_ >= coarse_min_score_ * ratio;
    LOG(INFO) << "AF: scan done focused=" << focused_ << " best_pos=" << best_pos_
              << " best=" << best_score_ << " coarse_min=" << coarse_min_score_
              << " edge=" << at_edge;
    locked_sharpness_ = std::max(best_score_, 0.0);
    // Park at the peak of the curve through the fine samples, near the best one.
    int32_t park = best_pos_;
    if (const auto peak = FitPeak(fine_scores_); peak.has_value()) {
        park = Quantize(std::clamp(static_cast<int32_t>(std::lround(*peak)), best_pos_ - margin,
                                   best_pos_ + margin));
    }
    if (park != position_) {
        MoveTo(park);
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
        lens_state_ = ANDROID_LENS_STATE_STATIONARY;
        af_state_ = ContinuousMode() && initial_scan_done_ ? PassiveState()
                                                           : ANDROID_CONTROL_AF_STATE_INACTIVE;
    }

    const bool region_set = af_region_ != std::array<float, 4>{0.0f, 0.0f, 0.0f, 0.0f};
    if (region_changed) {
        // What was measured before was elsewhere in the image.
        Rebase(/*rescaled=*/false);
        // In the other modes, only the trigger starts a scan.
        if (region_set && ContinuousMode() && !trigger_locked_) {
            initial_scan_done_ = true;
            BeginScan(/*active=*/false);
        }
    }

    if (ContinuousMode() && !initial_scan_done_ && state_ == State::kIdle && !trigger_locked_) {
        initial_scan_done_ = true;
        BeginScan(/*active=*/false);
    }

    switch (settings.af_trigger) {
        case ANDROID_CONTROL_AF_TRIGGER_START:
            if (mode_ == ANDROID_CONTROL_AF_MODE_AUTO) {
                // Let a scan of the same region finish.
                if (state_ == State::kIdle || !active_scan_ || scan_region_ != af_region_) {
                    initial_scan_done_ = true;
                    BeginScan(/*active=*/true);
                }
            } else if (ContinuousMode()) {
                if (state_ != State::kIdle) {
                    active_scan_ = true;
                    af_state_ = ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN;
                } else {
                    trigger_locked_ = true;
                    af_state_ = focused_ ? ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED
                                         : ANDROID_CONTROL_AF_STATE_NOT_FOCUSED_LOCKED;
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
                    af_state_ = PassiveState();
                    cooldown_frames_ = kRescanCooldownFrames;
                }
            }
            break;
        default:
            break;
    }
}

void FocusControl::Update(double sharpness, int64_t frame_timestamp_ns, bool exposure_settled) {
    if (!range_.has_value() || mode_ == ANDROID_CONTROL_AF_MODE_OFF) return;

    if (state_ == State::kIdle) {
        if (!ContinuousMode() || trigger_locked_) return;
        if (cooldown_frames_ > 0) {
            --cooldown_frames_;
            return;
        }
        // The brightness of some scenes never settles.
        if (!exposure_settled && exposure_frames_ < kMaxIdleExposureFrames) {
            ++exposure_frames_;
            return;
        }
        if (exposure_settled) exposure_frames_ = 0;
        if (locked_sharpness_ <= 0.0) {
            locked_sharpness_ = sharpness;
        } else {
            const bool changed = sharpness < locked_sharpness_ * kBlurDropRatio ||
                                 sharpness > locked_sharpness_ * kSharpJumpRatio;
            if (changed) {
                if (++blur_frames_ >= kBlurConfirmFrames) BeginScan(/*active=*/false);
            } else {
                blur_frames_ = 0;
                // Track slow scene drift so the reference does not go stale.
                if (sharpness > locked_sharpness_ * 0.85 &&
                    sharpness < locked_sharpness_ * 1.18) {
                    locked_sharpness_ = locked_sharpness_ * 0.95 + sharpness * 0.05;
                }
            }
        }
        return;
    }

    if (frame_timestamp_ns > 0 && move_time_ns_ > 0) {
        // Frame timestamps are end-of-readout; the exposure started about
        // one frame duration earlier and must begin after the VCM settled.
        if (frame_timestamp_ns < move_time_ns_ + settle_ns_ + frame_duration_ns_) return;
    } else if (settle_frames_ > 0) {
        --settle_frames_;
        return;
    }

    if (!scoring_) {
        // Meter first, the scan then holds AE.
        if (!exposure_settled && exposure_frames_ < kMaxExposureFrames) {
            ++exposure_frames_;
            return;
        }
        scoring_ = true;
    }

    if (state_ == State::kSettling) {
        if (sharpness > locked_sharpness_) locked_sharpness_ = sharpness;
        LockResult();
        return;
    }

    if (state_ == State::kFine && ++samples_ < kFineSamples) {
        sample_sum_ += sharpness;
        return;
    }
    if (state_ == State::kFine) {
        sharpness = (sample_sum_ + sharpness) / kFineSamples;
        samples_ = 0;
        sample_sum_ = 0.0;
        fine_scores_.push_back({position_, sharpness});
    }
    min_score_ = std::min(min_score_, sharpness);
    if (sharpness > best_score_) {
        best_score_ = sharpness;
        best_pos_ = position_;
    }
    const bool past_peak = state_ == State::kCoarse && PastPeak(sharpness);
    last_score_ = sharpness;

    if (!past_peak && scan_index_ < scan_positions_.size()) {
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

double FocusControl::MeasureSharpnessInRegion(const I420Image& image,
                                              const std::array<float, 4>& view) const {
    const float width = view[2] - view[0];
    const float height = view[3] - view[1];
    if (width <= 0.0f || height <= 0.0f) return MeasureSharpness(image);
    const std::array<float, 4> window = {
            std::clamp((af_region_[0] - view[0]) / width, 0.0f, 1.0f),
            std::clamp((af_region_[1] - view[1]) / height, 0.0f, 1.0f),
            std::clamp((af_region_[2] - view[0]) / width, 0.0f, 1.0f),
            std::clamp((af_region_[3] - view[1]) / height, 0.0f, 1.0f)};
    // No region, or one that is out of view.
    if (window[2] <= window[0] || window[3] <= window[1]) return MeasureSharpness(image);
    return MeasureSharpnessWindow(image, window[0], window[1], window[2], window[3]);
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
    // About as many samples for every size.
    const int step = width > 2048 ? 8 : width >= 640 ? 4 : 2;

    uint64_t grad_sum = 0;
    uint64_t luma_sum = 0;
    uint64_t count = 0;
    for (int row = y0; row + 2 <= y1 && row + 2 < height; row += step) {
        const uint8_t* cur = y + static_cast<size_t>(row) * stride;
        const uint8_t* down = y + static_cast<size_t>(row + 2) * stride;
        for (int col = x0; col + 2 <= x1 && col + 2 < width; col += step) {
            const int dx = cur[col + 2] - cur[col];
            const int dy = down[col] - cur[col];
            grad_sum += static_cast<uint32_t>(dx * dx + dy * dy);
            luma_sum += cur[col];
            ++count;
        }
    }
    if (count == 0) return 0.0;
    const double samples = static_cast<double>(count);
    const double mean = static_cast<double>(luma_sum) / samples;
    return static_cast<double>(grad_sum) / samples / std::max(mean * mean, 16.0);
}

}  // namespace aidl::android::hardware::camera::mainline
