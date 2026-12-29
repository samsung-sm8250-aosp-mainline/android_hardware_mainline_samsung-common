/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Isp"

#include "isp/HdrLook.h"

#include <algorithm>
#include <cmath>
#include <iterator>

#include <android-base/logging.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

// How far around to look, as a share of the width.
constexpr int kRadiusShare = 14;
// Contrast, in stops, from which on something is an edge rather than a detail.
constexpr double kEdge = 0.8;
// How much more details stand out in bright parts, where the curve leaves less contrast.
constexpr float kClarity = 1.0f;
// How much of the change depends on the spot itself rather than on what is around it.
constexpr float kGlobal = 0.1f;
// Share of the image that may be too bright all the same: the sun, or a lamp. What is
// small does not count for more than so many stops above the rest either, such as the sun
// between leaves: everything else would get dull.
constexpr double kTooBright = 0.004;
constexpr double kSmallBright = 0.03;
constexpr double kSmallStops = 1.2;
// Linear light of what is neither bright nor dark, for a scene that is darker around than
// that, how much of the difference to make up for, and by how many stops at most.
constexpr double kMiddle = 0.16;
constexpr double kLift = 0.5;
constexpr double kMostLift = 1.0;
// How much of what the middle gets the shadows get as well.
constexpr double kShadows = 0.6;

// The curves of the camera of this phone's own software, for scenes with more and more
// contrast: by how many stops to brighten what is so many half stops below the brightest.
struct Curve {
    double most;
    std::array<double, 22> stops;
};
constexpr Curve kCurves[] = {
        {0.0, {}},
        {1.12, {0.00, 0.15, 0.42, 0.67, 0.88, 1.02, 1.12, 1.11, 1.04, 0.93, 0.80,
                0.71, 0.60, 0.53, 0.49, 0.43, 0.37, 0.31, 0.27, 0.22, 0.16, 0.12}},
        {2.07, {0.00, 0.11, 0.36, 0.65, 0.93, 1.21, 1.53, 1.74, 1.90, 2.02, 2.07,
                2.07, 1.98, 1.83, 1.66, 1.43, 1.19, 0.97, 0.79, 0.65, 0.49, 0.39}},
        {2.60, {0.00, 0.06, 0.28, 0.59, 0.93, 1.28, 1.74, 2.05, 2.30, 2.48, 2.58,
                2.60, 2.51, 2.35, 2.15, 1.87, 1.59, 1.31, 1.08, 0.88, 0.69, 0.57}},
};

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

// By how many stops to brighten what is `below` stops below the brightest, where the middle
// gets `most` of them.
double Brighten(double below, double most) {
    if (below <= 0.0 || most <= 0.0) return 0.0;
    const Curve& last = *std::rbegin(kCurves);
    // Even more contrast than those are for takes more stops from white to the middle.
    const double stretch = std::max(most / last.most, 1.0);
    const double wanted = most / stretch;
    int i = 1;
    while (wanted > kCurves[i].most) ++i;
    const double part = (wanted - kCurves[i - 1].most) / (kCurves[i].most - kCurves[i - 1].most);
    const auto at = [](const Curve& curve, double x) {
        const int k = std::min(static_cast<int>(x), static_cast<int>(curve.stops.size()) - 2);
        const double f = std::min(x - k, 1.0);
        // The most that there is up to here, for the shadows.
        const double top = *std::max_element(curve.stops.begin(), curve.stops.begin() + k + 1);
        const double value = curve.stops[k] + (curve.stops[k + 1] - curve.stops[k]) * f;
        return value + (std::max(top, value) - value) * kShadows;
    };
    const double x = below / stretch * 2.0;
    return stretch * (at(kCurves[i - 1], x) * (1.0 - part) + at(kCurves[i], x) * part);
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
    std::vector<float>& slopes = squares;
    std::vector<float> offsets(count);
    for (size_t i = 0; i < count; ++i) {
        const float variance = std::max(square[i] - mean[i] * mean[i], 0.0f);
        slopes[i] = variance / (variance + static_cast<float>(kEdge * kEdge));
        const float smooth = 1.0f - slopes[i];
        const float bright = std::clamp((mean[i] + 2.0f) / 2.0f, 0.0f, 1.0f);
        const float flat = smooth * (1.0f + kClarity * bright * smooth * smooth);
        slopes[i] = 1.0f - flat * (1.0f - kGlobal);
        offsets[i] = mean[i] * flat * (1.0f - kGlobal);
    }
    std::vector<float> slope, offset;
    Blur(slopes, light.size, radius, &slope);
    Blur(offsets, light.size, radius, &offset);
    look.around.resize(count);
    for (size_t i = 0; i < count; ++i) look.around[i] = {slope[i], offset[i]};

    const std::vector<float> logarithms = values;
    const auto brightest = [&values](double share) -> double {
        const auto nth = values.begin() + static_cast<ptrdiff_t>(
                static_cast<double>(values.size() - 1) * (1.0 - share));
        std::nth_element(values.begin(), nth, values.end());
        return *nth;
    };
    const double brighter = std::log2(exposure);
    const double top = std::max(std::min(brightest(kTooBright),
                                         brightest(kSmallBright) + kSmallStops) + brighter, 0.0);
    // How bright it is around once it has as much contrast as an image can show.
    double mean_light = 0.0;
    for (size_t i = 0; i < count; ++i) {
        const double around = slope[i] * logarithms[i] + offset[i] + brighter;
        mean_light += around - top + Brighten(top - around, top);
    }
    mean_light /= static_cast<double>(count);
    // Without anything too bright there is nothing to make up for.
    const double lift = std::clamp(kLift * (std::log2(kMiddle) - mean_light), 0.0, kMostLift) *
                        std::min(top, 1.0);
    for (int i = 0; i < HdrLook::kSteps; ++i) {
        const double around = HdrLook::kFirst + i / HdrLook::kStepsPerStop + brighter;
        look.gain[i] = static_cast<float>(brighter - top + Brighten(top - around, top + lift) -
                                          std::max(around - top, 0.0));
    }
    LOG(DEBUG) << "HDR: the brightest is " << std::exp2(top)
              << " times what an ordinary image shows, the middle gets " << std::exp2(lift)
              << " times as bright";
    return look;
}

}  // namespace aidl::android::hardware::camera::mainline
