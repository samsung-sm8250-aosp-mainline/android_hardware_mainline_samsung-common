/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Isp"

#include "isp/Isp3A.h"

#include <linux/videodev2.h>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include <android-base/logging.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

constexpr double kTiny = 1e-4;

// Gain ratio range of real illuminants, tungsten to shade.
constexpr double kMinGainRatio = 0.3;
constexpr double kMaxGainRatio = 3.0;
// How fast AWB approaches a change, as a time constant.
constexpr double kAwbSeconds = 0.4;
// It need not look at every frame of a fast stream.
constexpr double kAwbInterval = 0.03;
// Changes of the gains, as logarithms, for AWB to start moving and to stop.
constexpr double kAwbStart = 0.025;
constexpr double kAwbStop = 0.006;
// Distance from the colours of real lights, as logarithms, at which something is
// probably not white: many lamps are a little green, few are purple.
constexpr double kGreenSigma = 0.10;
constexpr double kPurpleSigma = 0.055;
constexpr double kMaxSigmas = 2.5;
// Share of the image that has to look white to be half sure.
constexpr double kHalfSure = 0.02;
// Without anything white, or in the first frame.
constexpr double kDefaultTemperature = 4500.0;
// Colder and warmer light is not made up for entirely.
constexpr double kMinTemperature = 2500.0;
constexpr double kMaxTemperature = 10000.0;
// Exposure in seconds, times gain, that indoor scenes need more of, and that of
// daylight.
constexpr double kIndoorExposure = 1.0 / 250.0;
constexpr double kOutdoorExposure = 1.0 / 1200.0;

// How fast AE approaches the target, as a time constant; and when the user waits
// for it.
constexpr double kAeSeconds = 0.17;
constexpr double kAeSpotSeconds = 0.1;
// Time to tell the sensor everything, before it starts to read a frame.
constexpr int64_t kWriteNs = 2'000'000;
// By how many stops another exposure has to fit better than the one that a frame should have.
constexpr double kSureStops = 0.5;
// Stops off the target for AE to start moving, for how long, and to stop.
constexpr double kAeStart = 0.20;
constexpr double kAeStartSeconds = 0.08;
constexpr double kAeStop = 0.03;
// Much more than that does not wait.
constexpr double kAeAtOnce = 0.7;
// Largest correction from one frame: what it shows beyond is a guess.
constexpr double kMaxAeRatio = 8.0;
// This share of clipped samples means overexposed, whatever the mean, and by
// how much for more.
constexpr double kMaxSaturated = 0.12;
constexpr double kSaturatedPower = 0.35;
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
// Bands of flickering light weaker than this, relative to the brightness, do not
// matter if the longest exposure leaves them.
constexpr double kInvisibleBands = 0.02;

// Light that the lens scatters over the whole image, or what else brightens the
// darkest parts: how much of it to remove, at most as a share of the mean, and
// how fast.
constexpr double kBlackShare = 0.85;
constexpr double kMaxBlack = 0.022;
constexpr double kMaxBlackOfMean = 0.10;
constexpr double kBlackSeconds = 0.4;

// Share of the way to take in `seconds`.
double Approach(double seconds, double constant) {
    return 1.0 - std::exp(-seconds / constant);
}

}  // namespace

void Isp3A::Start(int32_t frame_height, int64_t frame_ns, int64_t now_ns) {
    converged_ = false;
    started_ = false;
    moving_ = false;
    off_target_frames_ = 0;
    timestamp_ns_ = last_timestamp_ns_ = 0;
    exposure_range_.reset();
    gain_range_.reset();
    frame_height_ = 0;
    frame_ns_ = frame_ns;
    line_ns_ = 0.0;
    readout_ns_ = static_cast<double>(frame_ns);
    gain_ = 0;
    settings_.clear();
    old_.reset();
    StopBracket();
    held_back_ = 1.0;
    flicker_.Reset();
    shown_ = {};
    if (sensor_ == nullptr) {
        shown_.digital = params_.digital_gain;
        total_ = shown_.total();
        settings_.push_back(shown_);
        return;
    }

    exposure_range_ = sensor_->GetControlRange(V4L2_CID_EXPOSURE);
    const auto exposure = sensor_->GetControl(V4L2_CID_EXPOSURE);
    if (!exposure_range_.has_value() || !exposure.has_value()) {
        exposure_range_.reset();
    } else {
        exposure_ = *exposure;
        shown_.exposure = std::max(exposure_, 1);
        base_max_exposure_ = exposure_range_->maximum;
        const auto vblank = sensor_->GetControl(V4L2_CID_VBLANK);
        if (frame_height > 0 && vblank.has_value() && *vblank >= 0) {
            frame_height_ = frame_height;
            base_vblank_ = vblank_ = *vblank;
            line_ns_ = static_cast<double>(frame_ns) / (frame_height_ + base_vblank_);
            const double known = tuning_ != nullptr && frame_ns > 0
                                         ? tuning_->ReadoutMs(frame_height, 1e9 / frame_ns)
                                         : 0.0;
            readout_ns_ = known > 0.0 ? known * 1e6 : frame_height_ * line_ns_;
        }
    }
    for (const uint32_t id : {V4L2_CID_ANALOGUE_GAIN, V4L2_CID_GAIN}) {
        const auto range = sensor_->GetControlRange(id);
        const auto gain = sensor_->GetControl(id);
        if (range.has_value() && gain.has_value() && range->minimum > 0) {
            gain_id_ = id;
            gain_range_ = range;
            gain_ = *gain;
            shown_.gain = std::max(static_cast<double>(gain_) / range->minimum, 1.0);
            break;
        }
    }
    total_ = shown_.total();
    settings_.push_back(shown_);
    params_.digital_gain = shown_.digital;
    if (last_total_ > 0.0 && line_ns_ > 0.0) {
        // The frames before this shows are known to be from another exposure.
        total_ = std::clamp(last_total_ * 1e9 / line_ns_, 1.0, MaxTotal());
        Program(now_ns);
    }
    LOG(DEBUG) << "AE: exposure "
               << (exposure_range_ ? std::to_string(exposure_) : std::string("n/a")) << ", gain "
               << (gain_range_ ? std::to_string(gain_) : std::string("n/a"));
}

void Isp3A::Stop() {
    if (started_ && line_ns_ > 0.0) last_total_ = total_ * line_ns_ * 1e-9;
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
    total_ = std::clamp(total_ * compensation / compensation_, 0.0, MaxTotal());
    compensation_ = compensation;
    converged_ = false;
}

void Isp3A::SetSpotMetering(bool spot, bool changed) {
    spot_ = spot;
    if (!changed) return;
    converged_ = false;
    // The user waits for it.
    moving_ = true;
}

void Isp3A::SetMaxFrameScale(double scale) {
    max_frame_scale_ = std::max(scale, 1.0);
}

double Isp3A::frame_scale() const {
    if (frame_height_ <= 0) return 1.0;
    return static_cast<double>(frame_height_ + vblank_) / (frame_height_ + base_vblank_);
}

void Isp3A::SetFrameScale(double scale) {
    if (frame_height_ <= 0) return;
    const int32_t lines = static_cast<int32_t>(
            std::lround((frame_height_ + base_vblank_) * std::max(scale, 1.0)));
    if (lines - frame_height_ == vblank_) return;
    const auto range = sensor_->GetControlRange(V4L2_CID_VBLANK);
    if (!range.has_value()) return;
    const int32_t vblank = std::clamp(lines - frame_height_, base_vblank_,
                                      std::max(range->maximum, base_vblank_));
    if (vblank != vblank_ && sensor_->SetControl(V4L2_CID_VBLANK, vblank)) vblank_ = vblank;
}

double Isp3A::MaxGain() const {
    return gain_range_ ? static_cast<double>(gain_range_->maximum) / gain_range_->minimum : 1.0;
}

double Isp3A::effort() const {
    const double lines = exposure_range_ ? std::max(base_max_exposure_, 1) : 1.0;
    return total_ / (lines * MaxGain());
}

double Isp3A::MaxTotal() const {
    double lines = 1.0;
    if (exposure_range_) {
        lines = std::max(base_max_exposure_, 1);
        if (frame_height_ > 0) lines += (frame_height_ + base_vblank_) * (max_frame_scale_ - 1.0);
    }
    return lines * MaxGain() * kMaxDigitalGain;
}

void Isp3A::StartBracket(const std::vector<double>& multiples) {
    if (!can_bracket() || settings_.empty()) return;
    if (settings_.back().bracket < 0) bracket_base_ = settings_.back();
    multiples_.insert(multiples_.end(), multiples.begin(), multiples.end());
}

void Isp3A::BeginFrame(int64_t timestamp_ns, int64_t now_ns) {
    last_timestamp_ns_ = timestamp_ns_;
    timestamp_ns_ = timestamp_ns > 0 ? timestamp_ns : now_ns;
    const double told = settings_.empty() ? 0.0 : settings_.back().total();
    const bool bracketed = !settings_.empty() && settings_.back().bracket >= 0;
    if (next_multiple_ < multiples_.size()) {
        // When frames are late, several arrive at once. One of the exposures would get
        // replaced by the next one before the sensor uses it.
        const double pause = static_cast<double>(now_ns - settings_.back().time_ns);
        if (!bracketed || pause > 0.7 * static_cast<double>(frame_ns_) * frame_scale()) {
            ProgramBracket(static_cast<int>(next_multiple_++), now_ns);
        }
        // Frames that are too long do not wait for more light.
    } else if (std::abs(total_ - told) > 1e-6 * told || bracketed ||
               frame_scale() > max_frame_scale_ * 1.001) {
        Program(now_ns);
    }
    if (settings_.empty()) return;
    if (sensor_ == nullptr || (!exposure_range_ && !gain_range_)) {
        shown_ = settings_.back();
        settings_.assign(1, shown_);
    } else {
        // What it is told applies to the frame after the next one that it starts to
        // read.
        const auto wait =
                static_cast<int64_t>(static_cast<double>(frame_ns_) * frame_scale() + readout_ns_) +
                (frame_ns_ > 0 ? kWriteNs : 0);
        while (settings_.size() > 1 && settings_[1].time_ns + wait <= timestamp_ns_) {
            old_ = settings_.front();
            settings_.pop_front();
        }
        shown_ = settings_.front();
    }
    params_.digital_gain = shown_.digital;
}

void Isp3A::CorrectSensitivity(double seen) {
    if (seen <= 0.0 || settings_.empty()) return;
    const auto off = [seen](const Setting& setting) {
        return std::abs(std::log2(setting.exposure * setting.gain / seen));
    };
    const double now = off(shown_) - kSureStops;
    const double next = settings_.size() > 1 ? off(settings_[1]) : INFINITY;
    const double old = old_.has_value() ? off(*old_) : INFINITY;
    if (next < std::min(now, old)) {
        old_ = settings_.front();
        settings_.pop_front();
        shown_ = settings_.front();
    } else if (old < now) {
        // The next frame shows the one after it.
        shown_ = *old_;
    }
    params_.digital_gain = shown_.digital;
}

double Isp3A::ChooseExposure(double total, double minimum, double maximum) const {
    const double wanted = std::clamp(total, minimum, maximum);
    if (line_ns_ <= 0.0) return wanted;
    const double period = 1e9 / flicker_.frequency() / line_ns_;
    // Less than one period is for light that is too bright to come from lamps.
    if (wanted < period || maximum < period) return wanted;
    if (wanted >= maximum) {
        const double turns = std::numbers::pi * maximum / period;
        if (std::abs(std::sin(turns)) / turns < kInvisibleBands) return maximum;
    }
    return std::clamp(std::floor(wanted / period) * period, minimum, maximum);
}

void Isp3A::Program(int64_t now_ns) {
    // Everything relative to the minimum gain (1x).
    Setting setting;
    setting.time_ns = now_ns;
    double target = total_;
    const double max_gain = MaxGain();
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
        if (scale != old_scale) {
            if (auto range = sensor_->GetControlRange(V4L2_CID_EXPOSURE)) exposure_range_ = range;
        }
        const int32_t minimum = std::max(exposure_range_->minimum, 1);
        int32_t maximum = std::max(exposure_range_->maximum, minimum);
        if (frame_height_ > 0) {
            const auto lines = static_cast<int32_t>((frame_height_ + base_vblank_) * (scale - 1.0));
            maximum = std::clamp(base_max_exposure_ + lines, minimum, maximum);
        }
        const auto exposure = static_cast<int32_t>(ChooseExposure(target, minimum, maximum));
        if (exposure != exposure_ && sensor_->SetControl(V4L2_CID_EXPOSURE, exposure)) {
            exposure_ = exposure;
        }
        // The exposure has to fit before the frame gets shorter.
        if (scale < old_scale) SetFrameScale(scale);
        setting.exposure = std::max(exposure_, 1);
        target /= setting.exposure;
    }
    // Digital gain makes up for the rest.
    setting.gain = SetGain(target, max_gain);
    target /= setting.gain;
    // Without sensor controls digital gain may also go below 1.
    const double min_digital = exposure_range_ || gain_range_ ? 1.0 : 1.0 / kMaxDigitalGain;
    setting.digital = std::clamp(target, min_digital, kMaxDigitalGain);
    total_ = setting.total();
    settings_.push_back(setting);
}

void Isp3A::ProgramBracket(int index, int64_t now_ns) {
    Setting setting = bracket_base_;
    setting.time_ns = now_ns;
    setting.bracket = index;
    double target = setting.exposure * setting.gain * multiples_[index];
    const int32_t minimum = std::max(exposure_range_->minimum, 1);
    // The frames stay as long as they are.
    const int32_t maximum = std::clamp(base_max_exposure_ + vblank_ - base_vblank_, minimum,
                                       std::max(exposure_range_->maximum, minimum));
    const auto exposure = static_cast<int32_t>(ChooseExposure(target, minimum, maximum));
    if (exposure != exposure_ && sensor_->SetControl(V4L2_CID_EXPOSURE, exposure)) {
        exposure_ = exposure;
    }
    setting.exposure = std::max(exposure_, 1);
    target /= setting.exposure;
    // More gain would not mean more light.
    setting.gain = SetGain(target, bracket_base_.gain);
    setting.digital = std::clamp(bracket_base_.total() / (setting.exposure * setting.gain), 1.0,
                                 kMaxDigitalGain);
    settings_.push_back(setting);
}

double Isp3A::SetGain(double factor, double max_gain) {
    if (!gain_range_) return 1.0;
    const int32_t step = std::max(gain_range_->step, 1);
    const int32_t steps = static_cast<int32_t>(
            (std::clamp(factor, 1.0, max_gain) - 1.0) * gain_range_->minimum / step + 1e-6);
    const int32_t gain = std::min(gain_range_->minimum + steps * step, gain_range_->maximum);
    if (gain != gain_ && sensor_->SetControl(gain_id_, gain)) gain_ = gain;
    return std::max(static_cast<double>(gain_) / gain_range_->minimum, 1.0);
}

void Isp3A::Update(const IspStats& stats) {
    if (!stats.valid) return;
    if (settings_.empty()) {
        settings_.push_back(shown_);
        total_ = shown_.total();
    }
    double seconds = last_timestamp_ns_ > 0
                             ? static_cast<double>(timestamp_ns_ - last_timestamp_ns_) * 1e-9
                             : static_cast<double>(frame_ns_) * 1e-9;
    if (seconds <= 0.0) seconds = 1.0 / 30.0;
    seconds = std::min(seconds, 0.2);

    if (line_ns_ > 0.0) {
        const double before = flicker_.frequency();
        flicker_.Update(stats.rows, timestamp_ns_, readout_ns_);
        // Choose the exposure again.
        if (flicker_.frequency() != before) total_ *= 1.0 + 1e-5;
    }
    awb_seconds_ += seconds;
    if (!awb_lock_ && (!awb_started_ || awb_seconds_ >= kAwbInterval)) {
        UpdateWhiteBalance(stats, awb_seconds_);
        awb_seconds_ = 0.0;
    }
    UpdateBlackPoint(stats, seconds);
    if (!ae_lock_) UpdateExposure(stats, seconds);
}

void Isp3A::UpdateExposure(const IspStats& stats, double seconds) {
    // Luminance (BT.601 weights) after white balance and digital gain,
    // metered towards the center of the frame.
    const double luminance = (0.299 * stats.red * params_.red_gain + 0.587 * stats.green +
                              0.114 * stats.blue * params_.blue_gain) *
                             params_.digital_gain * stats.metering_weight;
    const double dark =
            std::clamp(std::pow(gain_factor() / kDarkGain, -kDarkPower), kMinDarkTarget, 1.0);
    double ratio =
            std::min(target_luminance_ * dark * compensation_, 1.0) / std::max(luminance, kTiny);
    // Hold back for highlights, unless the user chose what to expose for. All of
    // it changes steadily with the exposure, or AE would go back and forth.
    double cap = kMaxAeRatio;
    if (stats.highlight > 0.0) {
        cap = std::min(cap, 0.98 * compensation_ / (stats.highlight * params_.digital_gain));
    }
    if (stats.saturated > 0.0) {
        cap = std::min(cap, std::pow(kMaxSaturated / stats.saturated, kSaturatedPower));
    }
    const double floor =
            spot_ ? 1.0 : std::clamp(kHighlightFloor * compensation_, kHighlightFloor, 1.0);
    const double held = std::max(std::min(ratio, cap), ratio * floor);
    held_back_ = ratio / held;
    ratio = std::clamp(held, 1.0 / kMaxAeRatio, kMaxAeRatio);

    double minimum = 1.0;
    if (exposure_range_) {
        minimum = std::max(exposure_range_->minimum, 1);
    } else if (!gain_range_) {
        minimum = 1.0 / kMaxDigitalGain;
    }
    const double goal = std::clamp(shown_.total() * ratio, minimum, std::max(MaxTotal(), minimum));
    const double off = std::log2(goal / total_);
    if (!started_) {
        // There is nothing to see yet that could change too fast.
        total_ = goal;
        const double shown_off = std::log2(goal / shown_.total());
        started_ = converged_ = std::abs(shown_off) < kAeStart;
        // The rest of the way as usual.
        moving_ = true;
        return;
    }
    if (std::abs(off) < kAeStop) {
        moving_ = false;
        off_target_frames_ = 0;
    } else if (!moving_) {
        off_target_frames_ = std::abs(off) > kAeStart ? off_target_frames_ + 1 : 0;
        moving_ = off_target_frames_ * seconds > kAeStartSeconds || std::abs(off) > kAeAtOnce;
    }
    if (moving_) total_ *= std::exp2(off * Approach(seconds, spot_ ? kAeSpotSeconds : kAeSeconds));
    converged_ = std::abs(off) < kAeStart;
}

std::optional<std::array<double, 3>> Isp3A::FindWhite(const IspStats& stats) const {
    if (stats.zone_count <= 0) return std::nullopt;
    // White things are among the brighter ones.
    std::vector<float> levels;
    levels.reserve(stats.zones.size());
    for (const auto& zone : stats.zones) levels.push_back(zone[1]);
    double bright = 0.0;
    if (!levels.empty()) {
        const auto nth = levels.begin() + static_cast<ptrdiff_t>(levels.size() * 9 / 10);
        std::nth_element(levels.begin(), nth, levels.end());
        bright = *nth;
    }

    // Outside at daytime there is only daylight, and it is much brighter than
    // anything else.
    double outdoors = 0.0;
    if (line_ns_ > 0.0 && stats.green > kTiny) {
        const double exposure = sensitivity() * line_ns_ * 1e-9 * 0.18 / stats.green;
        outdoors = std::clamp(
                std::log(exposure / kIndoorExposure) / std::log(kOutdoorExposure / kIndoorExposure),
                0.0, 1.0);
    }
    const double usual = 220.0 + (180.0 - 220.0) * outdoors;  // 1e6 / K
    const double spread = 120.0 + (45.0 - 120.0) * outdoors;

    double sum = 0.0;
    double red = 0.0;
    double blue = 0.0;
    for (const auto& zone : stats.zones) {
        if (zone[0] <= 0.0f || zone[1] <= 0.0f || zone[2] <= 0.0f) continue;
        const double r = std::log(zone[0] / zone[1]);
        const double b = std::log(zone[2] / zone[1]);
        const auto light = tuning_->NearestLight(r, b);
        const double sigmas = light.green / (light.green > 0.0 ? kGreenSigma : kPurpleSigma);
        if (std::abs(sigmas) > kMaxSigmas) continue;
        const double unusual = (1e6 / light.temperature - usual) / spread;
        const double weight = std::exp(-0.5 * (sigmas * sigmas + unusual * unusual)) *
                              std::min(zone[1] / bright, 1.0);
        sum += weight;
        red += weight * r;
        blue += weight * b;
    }
    if (sum <= 0.0) return std::nullopt;
    const double share = sum / stats.zone_count;
    const auto white = tuning_->Limit(red / sum, blue / sum, kMinTemperature, kMaxTemperature);
    return std::array<double, 3>{std::exp(-white[0]), std::exp(-white[1]),
                                 share / (share + kHalfSure)};
}

void Isp3A::UpdateWhiteBalance(const IspStats& stats, double seconds) {
    double red = 0.0;
    double blue = 0.0;
    double sure = 1.0;
    if (tuning_ != nullptr && tuning_->has_white()) {
        if (!awb_started_) {
            const auto usual = tuning_->Light(kDefaultTemperature);
            params_.red_gain = std::exp(-usual[0]);
            params_.blue_gain = std::exp(-usual[1]);
        }
        const auto white = FindWhite(stats);
        if (!white.has_value()) return;
        red = (*white)[0];
        blue = (*white)[1];
        sure = (*white)[2];
    } else {
        const bool filtered =
                stats.awb_red > kTiny && stats.awb_blue > kTiny && stats.awb_green > kTiny;
        const double mean_red = filtered ? stats.awb_red : stats.red;
        const double mean_green = filtered ? stats.awb_green : stats.green;
        const double mean_blue = filtered ? stats.awb_blue : stats.blue;
        if (stats.saturated > 0.2 || mean_red <= kTiny || mean_blue <= kTiny ||
            mean_green <= kTiny) {
            return;
        }
        red = std::clamp(mean_green / mean_red, kMinWhiteBalanceGain, kMaxWhiteBalanceGain);
        blue = std::clamp(mean_green / mean_blue, kMinWhiteBalanceGain, kMaxWhiteBalanceGain);
        // Keep the estimate on the illuminant locus, preserving the product.
        if (red / blue > kMaxGainRatio) {
            red = std::sqrt(kMaxGainRatio * red * blue);
            blue = red / kMaxGainRatio;
        } else if (red / blue < kMinGainRatio) {
            red = std::sqrt(kMinGainRatio * red * blue);
            blue = red / kMinGainRatio;
        }
    }
    const double red_off = std::log(red / params_.red_gain);
    const double blue_off = std::log(blue / params_.blue_gain);
    const double off = std::max(std::abs(red_off), std::abs(blue_off));
    if (off > kAwbStart) awb_moving_ = true;
    if (off < kAwbStop) awb_moving_ = false;
    // The first estimate is taken as it is.
    const double speed = awb_started_ ? Approach(seconds, kAwbSeconds) : 1.0;
    if (awb_moving_) {
        params_.red_gain *= std::exp(red_off * speed * sure);
        params_.blue_gain *= std::exp(blue_off * speed * sure);
    }
    awb_started_ = started_ || ae_lock_ || line_ns_ <= 0.0;
}

void Isp3A::UpdateBlackPoint(const IspStats& stats, double seconds) {
    const double gains[3] = {params_.red_gain, 1.0, params_.blue_gain};
    const double means[3] = {stats.red, stats.green, stats.blue};
    const double speed = black_started_ ? Approach(seconds, kBlackSeconds) : 1.0;
    double mean = 0.0;
    for (int i = 0; i < 3; ++i) mean += means[i] * gains[i] * params_.digital_gain / 3.0;
    const double limit = std::min(kMaxBlack, kMaxBlackOfMean * mean);
    for (int i = 0; i < 3; ++i) {
        const double dark = stats.dark[i] * gains[i] * params_.digital_gain;
        const double black = std::clamp(kBlackShare * dark, -limit, limit);
        params_.black[i] += (black - params_.black[i]) * speed;
    }
    black_started_ = started_;
}

double Isp3A::exposure_fraction() const {
    if (!exposure_range_.has_value() || exposure_range_->maximum <= 0) return 0.5;
    if (frame_height_ > 0) {
        return std::clamp(shown_.exposure / (frame_height_ + vblank_), 0.0001, 1.0);
    }
    return std::clamp(shown_.exposure / std::max(exposure_range_->maximum, 1), 0.0001, 1.0);
}

double Isp3A::gain_factor() const {
    return std::max(shown_.gain * shown_.digital, 1.0);
}

double Isp3A::readout_fraction() const {
    if (frame_height_ <= 0) return 1.0;
    if (frame_ns_ <= 0) return static_cast<double>(frame_height_) / (frame_height_ + vblank_);
    return std::min(readout_ns_ / (static_cast<double>(frame_ns_) * frame_scale()), 1.0);
}

}  // namespace aidl::android::hardware::camera::mainline
