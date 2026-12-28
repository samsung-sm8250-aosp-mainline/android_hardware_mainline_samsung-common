/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Isp"

#include "isp/HdrLook.h"

#include <algorithm>
#include <cmath>

#include <android-base/logging.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

// How far around to look, as a share of the width.
constexpr int kRadiusShare = 14;
// Contrast, in stops, from which on something is an edge rather than a detail.
constexpr double kEdge = 0.45;
// How much more details stand out in bright parts, where the curve leaves less contrast:
// for clouds. Not close to edges, where a narrow strip of sky would get too bright.
constexpr float kClarity = 6.0f;
// Share of the image that may be too bright all the same: the sun, or a lamp.
constexpr double kTooBright = 0.003;
// Linear light up to which nothing gets darker: walls, and faces.
constexpr double kKnee = 0.23;
// What the brightest parts become with a lot of contrast. The clouds of a bright sky
// need room above that.
constexpr double kHighlights = 0.55;
// Weight of a brightness that nothing in the image has, where the mean of those above
// kKnee is 1, and the most that one can have.
constexpr double kLeastWeight = 0.06;
constexpr double kMostWeight = 12.0;
// How much more contrast than in reality the brightest parts may get, for clouds.
constexpr double kSkyContrast = 0.8;
// Added right after kKnee, for a gradual change.
constexpr double kKneeWeight = 0.5;
// Darker than this, a scene with a lot of contrast gets brighter: by this power, and even
// more from one stop below, but by so many stops at most.
constexpr double kShadows = kKnee;
constexpr double kShadowPower = 0.32;
constexpr double kDeepShadowPower = 0.15;
constexpr double kShadowStops = 1.1;
// With a lot of contrast, all but the brightest parts get darker again by so many stops:
// five steps of the exposure compensation. That leaves the sky more contrast, too.
constexpr double kDarker = 5.0 / 6.0;
// Stops beyond an ordinary image that are a lot of contrast.
constexpr double kManyStops = 1.5;

// The mean of up to 2 * radius + 1 values around each, in both directions.
void Blur(const std::vector<float>& in, Size size, int radius, std::vector<float>* out) {
    const int width = size.width;
    const int height = size.height;
    std::vector<float> rows(in.size());
    for (int y = 0; y < height; ++y) {
        const float* const from = in.data() + static_cast<size_t>(y) * width;
        float* const to = rows.data() + static_cast<size_t>(y) * width;
        double sum = 0.0;
        for (int x = 0; x < std::min(radius, width); ++x) sum += from[x];
        for (int x = 0; x < width; ++x) {
            if (x + radius < width) sum += from[x + radius];
            if (x > radius) sum -= from[x - radius - 1];
            const int count = std::min(x + radius, width - 1) - std::max(x - radius, 0) + 1;
            to[x] = static_cast<float>(sum / count);
        }
    }
    out->resize(in.size());
    std::vector<double> sums(width);
    const auto add = [&](int y, double sign) {
        const float* const row = rows.data() + static_cast<size_t>(y) * width;
        for (int x = 0; x < width; ++x) sums[x] += sign * row[x];
    };
    for (int y = 0; y < std::min(radius, height); ++y) add(y, 1.0);
    for (int y = 0; y < height; ++y) {
        if (y + radius < height) add(y + radius, 1.0);
        if (y > radius) add(y - radius - 1, -1.0);
        const int count = std::min(y + radius, height - 1) - std::max(y - radius, 0) + 1;
        float* const to = out->data() + static_cast<size_t>(y) * width;
        for (int x = 0; x < width; ++x) to[x] = static_cast<float>(sums[x] / count);
    }
}

// Binary logarithms of what the brightness of every step becomes. `share` is how much
// of the image has it, and `top` the brightest there is.
std::array<double, HdrLook::kSteps> MakeCurve(const std::array<double, HdrLook::kSteps>& share,
                                              double exposure, double top) {
    constexpr int kSteps = HdrLook::kSteps;
    constexpr double kStep = 1.0 / HdrLook::kStepsPerStop;
    const double stops = std::log2(top);
    const double much = std::clamp(stops / kManyStops, 0.0, 1.0);
    const double knee = std::log2(kKnee);
    const double darker = kDarker * much;
    const double first = HdrLook::kFirst + std::log2(exposure);

    // The stops between the knee and the top have to fit in fewer. Those that a lot of
    // the image has keep more of their contrast, but never get more than there was: Ward's
    // histogram adjustment. Right after the knee it gets less slowly.
    std::array<double, kSteps> weights = {};
    double sum = 0.0;
    int count = 0;
    for (int i = 0; i < kSteps; ++i) {
        const double light = first + i * kStep;
        if (light <= knee || light > stops) continue;
        for (int j = -1; j <= 1; ++j) {
            weights[i] += share[std::clamp(i + j, 0, kSteps - 1)] * (2 - std::abs(j)) / 4.0;
        }
        sum += weights[i];
        ++count;
    }
    for (int i = 0; i < kSteps; ++i) {
        const double above = first + i * kStep - knee;
        weights[i] = sum > 0.0 ? std::min(weights[i] * count / sum, kMostWeight) : 1.0;
        weights[i] = kLeastWeight + weights[i] + kKneeWeight * std::max(1.0 - 2.0 * above, 0.0);
    }

    std::array<double, kSteps> curve;
    const auto fill = [&](double scale) {
        double value = 0.0;
        for (int i = 0; i < kSteps; ++i) {
            const double light = first + i * kStep;
            if (light <= knee) {
                value = light;
                const double dark = std::max(std::log2(kShadows) - light, 0.0);
                const double lift =
                        kShadowPower * dark + kDeepShadowPower * std::max(dark - 1.0, 0.0);
                curve[i] = light + std::min(lift, kShadowStops) * much - darker;
                continue;
            }
            const double from = std::max(light - kStep, knee);
            if (i == 0 || light - kStep <= knee) value = knee - darker;
            const double most =
                    1.0 + kSkyContrast * much * std::clamp(light - knee - 1.0, 0.0, 1.0);
            value += (light - from) * std::min(scale * weights[i], most);
            curve[i] = value;
        }
        // At the top itself, which is between two steps.
        const double last = (stops - first) / kStep;
        const int i = std::clamp(static_cast<int>(last), 0, kSteps - 2);
        const double part = std::clamp(last - i, 0.0, 1.0);
        return curve[i] + (curve[i + 1] - curve[i]) * part;
    };
    const double most = std::log2(kHighlights) * much;
    double low = 0.0, high = 1.0 / kLeastWeight;
    if (fill(high) <= most + 1e-3) return curve;
    for (int i = 0; i < 30; ++i) {
        const double middle = (low + high) / 2.0;
        (fill(middle) > most ? high : low) = middle;
    }
    fill(low);
    return curve;
}

}  // namespace

HdrLook MakeHdrLook(const HdrLight& light, double exposure) {
    HdrLook look;
    look.size = light.size;
    const size_t count = light.values.size();
    if (count == 0 || count != static_cast<size_t>(light.size.Area())) return look;

    // The guided filter of He et al., with the logarithm of the image as its guide.
    std::vector<float> values(count);
    std::vector<float> squares(count);
    const auto darkest = static_cast<float>(std::exp2(HdrLook::kFirst));
    for (size_t i = 0; i < count; ++i) {
        // Not NaN, either.
        const float value = light.values[i] > darkest ? light.values[i] : darkest;
        values[i] = std::log2(value);
        squares[i] = values[i] * values[i];
    }
    const int radius = std::max(std::max(light.size.width, light.size.height) / kRadiusShare, 1);
    std::vector<float> mean, square;
    Blur(values, light.size, radius, &mean);
    Blur(squares, light.size, radius, &square);
    const auto knee = static_cast<float>(std::log2(kKnee));
    std::vector<float>& slopes = squares;
    std::vector<float> offsets(count);
    for (size_t i = 0; i < count; ++i) {
        const float variance = std::max(square[i] - mean[i] * mean[i], 0.0f);
        slopes[i] = variance / (variance + static_cast<float>(kEdge * kEdge));
        const float smooth = 1.0f - slopes[i];
        const float bright = std::clamp((mean[i] - knee) / 2.0f, 0.0f, 1.0f);
        const float flat = smooth * (1.0f + kClarity * bright * smooth * smooth);
        slopes[i] = 1.0f - flat;
        offsets[i] = mean[i] * flat;
    }
    std::vector<float> slope, offset;
    Blur(slopes, light.size, radius, &slope);
    Blur(offsets, light.size, radius, &offset);
    look.around.resize(count);
    for (size_t i = 0; i < count; ++i) look.around[i] = {slope[i], offset[i]};

    const std::vector<float> logarithms = values;
    const auto nth = values.begin() +
                     static_cast<ptrdiff_t>(static_cast<double>(count - 1) * (1.0 - kTooBright));
    std::nth_element(values.begin(), nth, values.end());
    const double top = std::max(std::exp2(static_cast<double>(*nth)) * exposure, 1.0);
    // How bright it is around, rather than every detail.
    std::array<double, HdrLook::kSteps> share = {};
    for (size_t i = 0; i < count; ++i) {
        const double around = slope[i] * logarithms[i] + offset[i];
        const auto step =
                static_cast<int>(std::lround((around - HdrLook::kFirst) * HdrLook::kStepsPerStop));
        share[std::clamp(step, 0, HdrLook::kSteps - 1)] += 1.0;
    }
    const auto curve = MakeCurve(share, exposure, top);
    for (int i = 0; i < HdrLook::kSteps; ++i) {
        look.gain[i] = static_cast<float>(curve[i] - HdrLook::kFirst - i / HdrLook::kStepsPerStop);
    }
    LOG(DEBUG) << "HDR: the brightest is " << top << " times what an ordinary image shows";
    return look;
}

}  // namespace aidl::android::hardware::camera::mainline
