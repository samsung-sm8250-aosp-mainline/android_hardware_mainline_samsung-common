/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Isp"

#include "isp/Isp3A.h"

#include <linux/videodev2.h>

#include <algorithm>
#include <cmath>

#include <android-base/logging.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

// Share of the way to the target taken per update.
constexpr double kAwbSpeed = 0.15;
// Gain ratio range of real illuminants, tungsten to shade.
constexpr double kMinGainRatio = 0.3;
constexpr double kMaxGainRatio = 3.0;
// Exponent applied to the AE correction, < 1 to approach smoothly.
constexpr double kAeDamping = 0.7;
// Largest correction per AE update.
constexpr double kMaxAeStep = 4.0;
// More clipped samples than this means overexposed, whatever the mean.
constexpr double kMaxSaturated = 0.12;
// Digital gain up to which the frame rate is kept, and total gain.
constexpr double kMaxFullRateDigitalGain = 2.0;
constexpr double kMaxFullRateGain = 16.0;
// Above this gain the target gets lower, by this power of the gain: a dark scene
// should look like one, rather than be full of noise. Down to a share of it.
constexpr double kDarkGain = 4.0;
constexpr double kDarkPower = 0.17;
constexpr double kMinDarkTarget = 0.65;
// Share of the target that protecting highlights must leave, so that a window
// or a lamp does not turn everything else black.
constexpr double kHighlightFloor = 0.5;

}  // namespace

void Isp3A::Start(int32_t frame_height) {
    settle_frames_ = 0;
    converged_ = false;
    exposure_range_.reset();
    gain_range_.reset();
    frame_height_ = 0;
    if (sensor_ == nullptr) return;

    exposure_range_ = sensor_->GetControlRange(V4L2_CID_EXPOSURE);
    const auto exposure = sensor_->GetControl(V4L2_CID_EXPOSURE);
    if (!exposure_range_.has_value() || !exposure.has_value()) {
        exposure_range_.reset();
    } else {
        exposure_ = *exposure;
        base_max_exposure_ = exposure_range_->maximum;
        const auto vblank = sensor_->GetControl(V4L2_CID_VBLANK);
        if (frame_height > 0 && vblank.has_value() && *vblank >= 0) {
            frame_height_ = frame_height;
            base_vblank_ = vblank_ = *vblank;
        }
    }
    for (const uint32_t id : {V4L2_CID_ANALOGUE_GAIN, V4L2_CID_GAIN}) {
        const auto range = sensor_->GetControlRange(id);
        const auto gain = sensor_->GetControl(id);
        if (range.has_value() && gain.has_value() && range->minimum > 0) {
            gain_id_ = id;
            gain_range_ = range;
            gain_ = *gain;
            break;
        }
    }
    LOG(DEBUG) << "AE: exposure "
               << (exposure_range_ ? std::to_string(exposure_) : std::string("n/a")) << ", gain "
               << (gain_range_ ? std::to_string(gain_) : std::string("n/a"));
}

void Isp3A::Stop() {
    SetFrameScale(1.0);
}

void Isp3A::SetLocks(bool ae, bool awb) {
    ae_lock_ = ae;
    awb_lock_ = awb;
}

void Isp3A::SetAeCompensation(double ev) {
    const double compensation = std::exp2(ev);
    if (compensation == compensation_) return;
    // How far to go is known, so do not wait for the statistics.
    const double ratio = compensation / compensation_;
    compensation_ = compensation;
    converged_ = false;
    Expose(ratio);
}

void Isp3A::SetSpotMetering(bool spot, bool changed) {
    spot_ = spot;
    if (changed) converged_ = false;
}

void Isp3A::SetMaxFrameScale(double scale) {
    max_frame_scale_ = std::max(scale, 1.0);
    // Shorten frames now, a fixed frame rate can not wait for more light.
    if (frame_scale() > max_frame_scale_ * 1.001) Expose(1.0);
}

double Isp3A::frame_scale() const {
    if (frame_height_ <= 0) return 1.0;
    return static_cast<double>(frame_height_ + vblank_) / (frame_height_ + base_vblank_);
}

void Isp3A::SetFrameScale(double scale) {
    if (frame_height_ <= 0) return;
    const auto range = sensor_->GetControlRange(V4L2_CID_VBLANK);
    if (!range.has_value()) return;
    const int32_t lines = static_cast<int32_t>(
            std::lround((frame_height_ + base_vblank_) * std::max(scale, 1.0)));
    const int32_t vblank = std::clamp(lines - frame_height_, base_vblank_,
                                      std::max(range->maximum, base_vblank_));
    if (vblank != vblank_ && sensor_->SetControl(V4L2_CID_VBLANK, vblank)) vblank_ = vblank;
}

void Isp3A::Update(const IspStats& stats) {
    if (!stats.valid) return;

    constexpr double kTiny = 1e-4;
    const bool filtered =
            stats.awb_red > kTiny && stats.awb_blue > kTiny && stats.awb_green > kTiny;
    const double mean_red = filtered ? stats.awb_red : stats.red;
    const double mean_green = filtered ? stats.awb_green : stats.green;
    const double mean_blue = filtered ? stats.awb_blue : stats.blue;
    if (!awb_lock_ && stats.saturated <= 0.2 && mean_red > kTiny && mean_blue > kTiny &&
        mean_green > kTiny) {
        double red = std::clamp(mean_green / mean_red, kMinWhiteBalanceGain, kMaxWhiteBalanceGain);
        double blue =
                std::clamp(mean_green / mean_blue, kMinWhiteBalanceGain, kMaxWhiteBalanceGain);
        // Keep the estimate on the illuminant locus, preserving the product.
        if (red / blue > kMaxGainRatio) {
            red = std::sqrt(kMaxGainRatio * red * blue);
            blue = red / kMaxGainRatio;
        } else if (red / blue < kMinGainRatio) {
            red = std::sqrt(kMinGainRatio * red * blue);
            blue = red / kMinGainRatio;
        }
        const bool settled = awb_started_ && std::abs(red / params_.red_gain - 1.0) < 0.015 &&
                             std::abs(blue / params_.blue_gain - 1.0) < 0.015;
        if (!settled) {
            // The first estimate is taken as it is.
            const double speed = awb_started_ ? kAwbSpeed : 1.0;
            params_.red_gain += (red - params_.red_gain) * speed;
            params_.blue_gain += (blue - params_.blue_gain) * speed;
        }
        awb_started_ = true;
    }

    if (ae_lock_) return;
    if (settle_frames_ > 0) {
        --settle_frames_;
        return;
    }
    // Luminance (BT.601 weights) after white balance and digital gain,
    // metered towards the center of the frame.
    const double luminance = (0.299 * stats.red * params_.red_gain + 0.587 * stats.green +
                              0.114 * stats.blue * params_.blue_gain) *
                             params_.digital_gain * stats.metering_weight;
    const double dark =
            std::clamp(std::pow(gain_factor() / kDarkGain, -kDarkPower), kMinDarkTarget, 1.0);
    double ratio =
            std::min(target_luminance_ * dark * compensation_, 1.0) / std::max(luminance, kTiny);
    // Hold back for highlights, unless the user chose what to expose for.
    double cap = ratio;
    if (stats.highlight > 0.0) {
        cap = std::min(cap, std::max(0.98 * compensation_ /
                                             (stats.highlight * params_.digital_gain),
                                     0.7));
    }
    if (stats.saturated > kMaxSaturated) cap = std::min(cap, 0.7);
    const double floor =
            spot_ ? 1.0 : std::clamp(kHighlightFloor * compensation_, kHighlightFloor, 1.0);
    ratio = std::max(cap, ratio * floor);
    if (ratio < kTolerance && ratio > 1.0 / kTolerance) {
        converged_ = true;
        return;
    }
    ratio = std::clamp(std::pow(ratio, kAeDamping), 1.0 / kMaxAeStep, kMaxAeStep);
    const double digital_gain = params_.digital_gain;
    Expose(ratio);
    // Out of range: this is as good as it gets.
    converged_ = settle_frames_ == 0 && params_.digital_gain == digital_gain;
}

void Isp3A::Expose(double ratio) {
    // Everything relative to the minimum gain (1x).
    const double exposure = exposure_range_ ? std::max(exposure_, 1) : 1.0;
    const double gain = gain_range_ ? static_cast<double>(gain_) / gain_range_->minimum : 1.0;
    double target = exposure * gain * params_.digital_gain * ratio;

    const double max_gain =
            gain_range_ ? static_cast<double>(gain_range_->maximum) / gain_range_->minimum : 1.0;
    int32_t new_exposure = exposure_;
    if (exposure_range_) {
        // Longer frames only once a lot of gain, or all there is, does not
        // suffice, as they cost frame rate.
        const double old_scale = frame_scale();
        double scale = 1.0;
        if (frame_height_ > 0 && max_frame_scale_ > 1.0) {
            scale = std::clamp(
                    target / std::min(max_gain * kMaxFullRateDigitalGain, kMaxFullRateGain) /
                            std::max(base_max_exposure_, 1),
                    1.0, max_frame_scale_);
        }
        if (scale > old_scale) SetFrameScale(scale);
        // The range follows the frame length, which may have changed.
        if (auto range = sensor_->GetControlRange(V4L2_CID_EXPOSURE)) exposure_range_ = range;
        const int32_t minimum = std::max(exposure_range_->minimum, 1);
        int32_t maximum = std::max(exposure_range_->maximum, minimum);
        if (frame_height_ > 0) {
            const auto lines = static_cast<int32_t>((frame_height_ + base_vblank_) * (scale - 1.0));
            maximum = std::clamp(base_max_exposure_ + lines, minimum, maximum);
        }
        new_exposure = static_cast<int32_t>(
                std::clamp(target, static_cast<double>(minimum), static_cast<double>(maximum)));
        target /= new_exposure;
        if (new_exposure != exposure_ && sensor_->SetControl(V4L2_CID_EXPOSURE, new_exposure)) {
            exposure_ = new_exposure;
            settle_frames_ = kSettleFrames;
        }
        // The exposure has to fit before the frame gets shorter.
        if (scale < old_scale) SetFrameScale(scale);
    }
    int32_t new_gain = gain_;
    if (gain_range_) {
        const double factor = std::clamp(target, 1.0, max_gain);
        const int32_t step = std::max(gain_range_->step, 1);
        new_gain = gain_range_->minimum +
                   static_cast<int32_t>(std::lround((factor - 1.0) * gain_range_->minimum / step)) *
                           step;
        new_gain = std::clamp(new_gain, gain_range_->minimum, gain_range_->maximum);
        target /= static_cast<double>(new_gain) / gain_range_->minimum;
    }
    // Without sensor controls digital gain may also go below 1.
    const double min_digital = exposure_range_ || gain_range_ ? 1.0 : 1.0 / kMaxDigitalGain;
    params_.digital_gain = std::clamp(target, min_digital, kMaxDigitalGain);

    if (gain_range_ && new_gain != gain_ && sensor_->SetControl(gain_id_, new_gain)) {
        gain_ = new_gain;
        settle_frames_ = kSettleFrames;
    }
}

}  // namespace aidl::android::hardware::camera::mainline

namespace aidl::android::hardware::camera::mainline {

double Isp3A::exposure_fraction() const {
    if (!exposure_range_.has_value() || exposure_range_->maximum <= 0) return 0.5;
    const auto range = sensor_->GetControlRange(V4L2_CID_EXPOSURE);
    const int32_t maximum = std::max(range.value_or(*exposure_range_).maximum, 1);
    return std::clamp(static_cast<double>(exposure_) / maximum, 0.0001, 1.0);
}

double Isp3A::analogue_gain() const {
    if (!gain_range_.has_value() || gain_range_->minimum <= 0) return 1.0;
    return std::max(static_cast<double>(gain_) / gain_range_->minimum, 1.0);
}

double Isp3A::gain_factor() const {
    return std::max(analogue_gain() * params_.digital_gain, 1.0);
}

double Isp3A::readout_fraction() const {
    if (frame_height_ <= 0) return 1.0;
    return static_cast<double>(frame_height_) / (frame_height_ + vblank_);
}

}  // namespace aidl::android::hardware::camera::mainline
