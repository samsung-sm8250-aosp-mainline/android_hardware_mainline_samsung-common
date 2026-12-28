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
// Below this there is nothing to see, and the lens goes to the far end.
constexpr double kNothingRatio = 1.08;
// Relative sharpness change in continuous AF that triggers a re-scan.
constexpr double kBlurDropRatio = 0.65;
constexpr double kSharpJumpRatio = 1.60;
// How far the lens lags behind.
constexpr int64_t kLensLagNs = 8'000'000;
// The lens does not get far in less time than this.
constexpr int64_t kMinStepNs = 10'000'000;
constexpr int64_t kSlowFrameNs = 33'333'333;
// The sweep stops when two positions in a row are this much less sharp than the
// best one.
constexpr double kPastPeakRatio = 0.80;
// The sharpness at the peak may be this much less than on the way there.
constexpr double kConfirmRatio = 0.85;
constexpr size_t kMaxMoves = 16;
// Smallest part of the view to focus on, each way.
constexpr float kMinWindow = 0.08f;

// The sharpest position by a least squares fit through all of `scores`, which
// is less sensitive to noise than the few samples around the best one. The
// reciprocal of the sharpness is close to a parabola around the focus.
std::optional<double> FitPeak(const std::vector<std::pair<double, double>>& scores) {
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

int64_t Now() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
}

}  // namespace

void FocusControl::Start() {
    state_ = State::kIdle;
    scan_positions_.clear();
    scan_index_ = 0;
    samples_.clear();
    moves_.clear();
    active_scan_ = false;
    initial_scan_done_ = false;
    trigger_locked_ = false;
    focused_ = false;
    locked_sharpness_ = 0.0;
    cooldown_frames_ = 0;
    blur_frames_ = 0;
    exposure_frames_ = 0;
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

int FocusControl::Frames(int count) const {
    if (frame_ns_ <= 0 || frame_ns_ >= kSlowFrameNs) return count;
    return static_cast<int>((count * kSlowFrameNs + frame_ns_ - 1) / frame_ns_);
}

int32_t FocusControl::RestPosition() const {
    // The driver knows better than to use the end of the range, which may be
    // beyond what is infinitely far away.
    const int32_t position = range_->default_value;
    return position >= range_->minimum && position <= range_->maximum ? position : range_->minimum;
}

std::array<float, 4> FocusControl::window() const {
    std::array<float, 4> result;
    for (int i = 0; i < 2; ++i) {
        const float begin = view_[i], size = view_[i + 2] - view_[i];
        result[i] = std::max(af_region_[i], begin);
        result[i + 2] = std::min(af_region_[i + 2], view_[i + 2]);
        if (result[i + 2] > result[i]) {
            // Too few details say nothing.
            const float middle = (result[i] + result[i + 2]) / 2.0f;
            const float half = std::max(result[i + 2] - result[i], kMinWindow * size) / 2.0f;
            result[i] = std::max(middle - half, begin);
            result[i + 2] = std::min(middle + half, view_[i + 2]);
            continue;
        }
        // No region, or one that is out of view.
        for (int k = 0; k < 2; ++k) {
            const float middle = (view_[k] + view_[k + 2]) / 2.0f;
            const float quarter = (view_[k + 2] - view_[k]) / 4.0f;
            result[k] = middle - quarter;
            result[k + 2] = middle + quarter;
        }
        break;
    }
    return result;
}

void FocusControl::MoveTo(int32_t pos) {
    pos = Quantize(pos);
    if (pos == position_) return;
    if (lens_ != nullptr && !lens_->SetControl(V4L2_CID_FOCUS_ABSOLUTE, pos)) return;
    position_ = pos;
    moves_.emplace_back(Now(), pos);
    if (moves_.size() > kMaxMoves) moves_.pop_front();
}

std::optional<double> FocusControl::PositionDuring(int64_t frame_timestamp_ns) const {
    if (frame_timestamp_ns <= 0 || moves_.empty()) return position_;
    // Rows are read, and before that exposed, one after the other.
    const std::array<float, 4> region = window();
    const double row = (region[1] + region[3]) / 2.0;
    const int64_t end = frame_timestamp_ns -
                        static_cast<int64_t>(static_cast<double>(readout_ns_) * (1.0 - row)) -
                        kLensLagNs;
    const int64_t begin = end - std::max<int64_t>(exposure_ns_, 1'000'000);
    double sum = 0.0;
    int32_t lowest = std::numeric_limits<int32_t>::max();
    int32_t highest = std::numeric_limits<int32_t>::min();
    for (size_t i = 0; i < moves_.size(); ++i) {
        // Where it was before the first one is not known.
        const int64_t from = std::max(moves_[i].first, begin);
        const int64_t to = i + 1 < moves_.size() ? std::min(moves_[i + 1].first, end) : end;
        if (i == 0 && moves_[0].first > begin) return std::nullopt;
        if (to <= from) continue;
        sum += static_cast<double>(moves_[i].second) * static_cast<double>(to - from);
        lowest = std::min(lowest, moves_[i].second);
        highest = std::max(highest, moves_[i].second);
    }
    if (lowest > highest || highest - lowest > std::max(scan_step_ * 5 / 2, 1)) return std::nullopt;
    return sum / static_cast<double>(end - begin);
}

void FocusControl::BeginSweep(State state, int32_t from, int32_t to, int steps) {
    scan_positions_.clear();
    for (int i = 0; i <= steps; ++i) {
        const int32_t pos =
                Quantize(from + static_cast<int32_t>(static_cast<int64_t>(to - from) * i / steps));
        if (scan_positions_.empty() || scan_positions_.back() != pos)
            scan_positions_.push_back(pos);
    }
    state_ = state;
    scan_step_ = std::max(std::abs(to - from) / steps, 1);
    samples_.clear();
    // Frames from before do not count, see PositionDuring().
    moves_.clear();
    MoveTo(scan_positions_[0]);
    if (moves_.empty()) moves_.emplace_back(Now(), position_);
    scan_index_ = 1;
    wait_frames_ = 0;
    lens_state_ = ANDROID_LENS_STATE_MOVING;
}

void FocusControl::BeginScan(bool active) {
    if (!range_.has_value()) return;
    active_scan_ = active;
    scan_region_ = af_region_;
    exposure_frames_ = 0;
    trigger_locked_ = false;
    refined_ = false;
    exposure_changed_ = false;
    min_score_ = std::numeric_limits<double>::max();
    best_score_ = 0.0;
    af_state_ = active ? ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN
                       : ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN;
    lens_state_ = ANDROID_LENS_STATE_MOVING;
    if (active) {
        BeginFirstSweep();
    } else {
        state_ = State::kWait;
    }
}

void FocusControl::BeginFirstSweep() {
    // From the end the lens is closer to.
    const bool up = position_ - range_->minimum <= range_->maximum - position_;
    BeginSweep(State::kSweep, up ? range_->minimum : range_->maximum,
               up ? range_->maximum : range_->minimum, kSweepSteps);
}

void FocusControl::LockResult() {
    LOG(INFO) << "AF: " << (focused_ ? "focused" : "not focused") << " at " << position_
              << ", sharpness " << min_score_ << " to " << best_score_ << ", at the peak "
              << locked_sharpness_;
    state_ = State::kIdle;
    lens_state_ = ANDROID_LENS_STATE_STATIONARY;
    exposure_frames_ = 0;
    // There may be nothing to focus on: do not hunt all the time.
    cooldown_frames_ = Frames(focused_ ? kRescanCooldownFrames : 3 * kRescanCooldownFrames);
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

bool FocusControl::PastPeak() const {
    if (samples_.size() < 4) return false;
    const auto best =
            std::max_element(samples_.begin(), samples_.end(),
                             [](const auto& a, const auto& b) { return a.second < b.second; });
    double lowest = best->second;
    for (const auto& sample : samples_) lowest = std::min(lowest, sample.second);
    const double limit = best->second * kPastPeakRatio;
    // There may be several samples for a position.
    const auto past = [&](const auto& sample, double steps) {
        return sample.second < limit && std::abs(sample.first - best->first) >= steps * scan_step_;
    };
    return best->second >= lowest * kPeakRatio && samples_.end() - best > 2 &&
           past(samples_.end()[-1], 1.5) && past(samples_.end()[-2], 0.7);
}

void FocusControl::GoToPeak() {
    const auto best =
            std::max_element(samples_.begin(), samples_.end(),
                             [](const auto& a, const auto& b) { return a.second < b.second; });
    if (best == samples_.end()) {
        // No usable frames at all.
        focused_ = false;
        locked_sharpness_ = 0.0;
        LockResult();
        return;
    }
    for (const auto& sample : samples_) min_score_ = std::min(min_score_, sample.second);
    // Between the wide steps it may have been sharper than in any frame.
    best_score_ = state_ == State::kSweep ? best->second : std::max(best_score_, best->second);
    // The peak of the curve through the samples around the best one.
    std::vector<std::pair<double, double>> around;
    for (const auto& sample : samples_) {
        const double distance = std::abs(sample.first - best->first) / scan_step_;
        if (distance <= 1.2 || (distance <= 2.2 && sample.second >= 0.4 * best->second)) {
            around.push_back(sample);
        }
    }
    double peak = best->first;
    if (const auto fit = FitPeak(around); fit.has_value()) {
        peak = std::clamp(*fit, peak - scan_step_, peak + scan_step_);
    }
    if (state_ == State::kSweep) {
        const double margin = scan_step_ / 3.0;
        const bool at_edge =
                best->first <= range_->minimum + margin || best->first >= range_->maximum - margin;
        focused_ = best_score_ >= min_score_ * (at_edge ? kEdgePeakRatio : kPeakRatio);
    }
    // A second look that also finds nothing is the last word.
    if (refined_) focused_ = best_score_ >= min_score_ * kPeakRatio;
    if (state_ == State::kSweep && focused_) {
        // Once more in smaller steps, back from where the lens is now.
        const double reach = position_ > peak ? 0.75 * scan_step_ : -0.75 * scan_step_;
        BeginSweep(State::kFine, Quantize(static_cast<int32_t>(std::lround(peak + reach))),
                   Quantize(static_cast<int32_t>(std::lround(peak - reach))), kFineSteps);
        return;
    }
    if (best_score_ < min_score_ * kNothingRatio) peak = RestPosition();
    MoveTo(static_cast<int32_t>(std::lround(peak)));
    locked_sharpness_ = best_score_;
    state_ = State::kConfirm;
    wait_frames_ = 0;
    lens_state_ = ANDROID_LENS_STATE_MOVING;
}

void FocusControl::Rebase() {
    if (state_ != State::kIdle) return;
    // Continuous AF takes a new reference when it looks again.
    locked_sharpness_ = 0.0;
    blur_frames_ = 0;
    cooldown_frames_ = std::max(cooldown_frames_, Frames(kBlurConfirmFrames));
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
        Rebase();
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
                    // The user waits for it now.
                    if (state_ == State::kWait) BeginFirstSweep();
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
                    cooldown_frames_ = Frames(kRescanCooldownFrames);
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
        if (!exposure_settled && exposure_frames_ < Frames(kMaxIdleExposureFrames)) {
            ++exposure_frames_;
            return;
        }
        if (exposure_settled) exposure_frames_ = 0;
        if (exposure_settled && exposure_changed_ && !focused_) {
            // It may have been too dark, or too bright, to see something.
            BeginScan(/*active=*/false);
            return;
        }
        if (locked_sharpness_ <= 0.0) {
            locked_sharpness_ = sharpness;
        } else {
            const bool changed = sharpness < locked_sharpness_ * kBlurDropRatio ||
                                 sharpness > locked_sharpness_ * kSharpJumpRatio;
            if (changed) {
                if (++blur_frames_ >= Frames(kBlurConfirmFrames)) BeginScan(/*active=*/false);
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

    if (state_ == State::kWait) {
        // Details get lost where the image is too bright, for example.
        if (exposure_settled || ++exposure_frames_ >= Frames(kMaxExposureFrames)) {
            BeginFirstSweep();
        }
        return;
    }
    exposure_changed_ |= !exposure_settled;
    const std::optional<double> position = PositionDuring(frame_timestamp_ns);
    if (state_ == State::kConfirm) {
        const bool arrived = position.has_value() && std::abs(*position - position_) < 1.0;
        if (!arrived && ++wait_frames_ < Frames(kMaxWaitFrames)) return;
        if (arrived && sharpness < best_score_ * kConfirmRatio && focused_ && !refined_) {
            // Something moved, or the exposure changed: look again, close by.
            refined_ = true;
            best_score_ = 0.0;
            const int32_t reach = scan_step_ * 3;
            const int32_t at = position_;
            BeginSweep(State::kFine, Quantize(at - reach), Quantize(at + reach), 2 * kFineSteps);
            return;
        }
        if (arrived) locked_sharpness_ = sharpness;
        LockResult();
        return;
    }

    if (position.has_value()) samples_.emplace_back(*position, sharpness);
    const bool more = scan_index_ < scan_positions_.size();
    if (more && !(state_ == State::kSweep && PastPeak())) {
        // Without waiting for a frame that shows the last position: which one
        // shows what is known afterwards.
        if (frame_timestamp_ns <= 0 || Now() - moves_.back().first >= kMinStepNs) {
            MoveTo(scan_positions_[scan_index_++]);
        }
        return;
    }
    const bool arrived =
            position.has_value() && std::abs(*position - scan_positions_.back()) < 0.3 * scan_step_;
    if (more || arrived || ++wait_frames_ >= Frames(kMaxWaitFrames)) GoToPeak();
}

double FocusControl::MeasureSharpness(const I420Image& image) {
    return MeasureSharpnessWindow(image, 0.25f, 0.25f, 0.75f, 0.75f);
}

double FocusControl::MeasureSharpnessInRegion(const I420Image& image) const {
    const std::array<float, 4> region = window();
    return MeasureSharpnessWindow(image, region[0], region[1], region[2], region[3]);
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
