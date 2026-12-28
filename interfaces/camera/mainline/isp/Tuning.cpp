/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Tuning"

#include "isp/Tuning.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

#include <android-base/file.h>
#include <android-base/logging.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

// Gains between which the values for the dark take over.
constexpr double kBrightGain = 8.0;
constexpr double kDarkGain = 16.0;

double Ramp(double value, double from, double to) {
    return std::clamp((value - from) / (to - from), 0.0, 1.0);
}

// Doublings of a gain, 0 for none.
double Stops(double gain) {
    return std::log2(std::max(gain, 1.0));
}

// Reads the remaining numbers of a line; false for anything else.
template <typename T>
bool ReadNumbers(std::istringstream& line, std::vector<T>* numbers) {
    T number;
    while (line >> number) {
        if (!std::isfinite(number)) return false;
        numbers->push_back(number);
    }
    return line.eof();
}

}  // namespace

double ToneCurve(const std::array<double, 7>& tone, double linear) {
    const double x = std::sqrt(std::clamp(linear, 0.0, 1.0));
    const double over = x * (tone[0] + x * (tone[1] + x * (tone[2] + x * tone[3])));
    const double under = 1.0 + x * (tone[4] + x * (tone[5] + x * tone[6]));
    return under > 0.0 ? over / under : 0.0;
}

std::unique_ptr<Tuning> Tuning::Load(const std::string& path) {
    std::string text;
    if (!::android::base::ReadFileToString(path, &text)) {
        PLOG(ERROR) << path;
        return nullptr;
    }
    auto tuning = Parse(text);
    if (tuning == nullptr) {
        LOG(ERROR) << path << ": not usable";
    } else {
        LOG(INFO) << "using " << path;
    }
    return tuning;
}

std::unique_ptr<Tuning> Tuning::Parse(const std::string& text) {
    auto tuning = std::make_unique<Tuning>();
    std::istringstream lines(text);
    std::string content;
    for (int number = 1; std::getline(lines, content); ++number) {
        std::istringstream line(content.substr(0, content.find('#')));
        std::string key;
        if (!(line >> key)) continue;
        const auto failed = [&] {
            LOG(ERROR) << "line " << number << ": bad \"" << key << "\"";
            return nullptr;
        };
        int color = -1;
        if (key == "lens") {
            std::string name;
            line >> name;
            color = name == "red" ? 0 : name == "green" ? 1 : name == "blue" ? 2 : -1;
            if (color < 0) return failed();
        }
        std::vector<double> values;
        if (!ReadNumbers(line, &values)) return failed();
        const auto matrix = [&](size_t first) -> std::vector<Matrix> {
            Matrix result;
            for (size_t i = 0; i < result.size(); ++i) {
                result[i] = values[first + i];
                if (std::abs(result[i]) > 4.0) return {};
            }
            for (int row = 0; row < 3; ++row) {
                const double sum = result[3 * row] + result[3 * row + 1] + result[3 * row + 2];
                if (std::abs(sum - 1.0) > 0.05) return {};  // would tint white
            }
            return {result};
        };
        const bool zone = values.size() > 2 && values[0] > 0.0 && values[1] >= values[0];
        if (key == "black" && values.size() == 2 && values[1] >= 0.0 && values[1] < 1023.0) {
            tuning->black_[Stops(values[0])] = values[1];
        } else if (key == "noise" && values.size() == 4 &&
                   *std::min_element(values.begin(), values.end()) >= 0.0) {
            tuning->noise_shot_ = values[0];
            tuning->noise_read_ = values[1];
            tuning->noise_floor_ = values[2];
            tuning->noise_width_ = values[3];
        } else if (key == "white" && values.size() == 3 && values[0] >= 1000.0 && values[1] > 0.0 &&
                   values[2] > 0.0) {
            const double mired = 1e6 / values[0];
            auto& white = tuning->white_;
            if (!white.empty() && white.back().first >= mired) return failed();
            white.push_back({mired, {std::log(values[1]), std::log(values[2])}});
        } else if (key == "readout" && values.size() == 3 && values[0] >= 1.0 && values[1] > 0.0 &&
                   values[2] > 0.0 && values[2] * values[1] <= 1000.0) {
            tuning->readouts_.push_back({static_cast<int>(values[0]), values[1], values[2]});
        } else if (key == "saturation" && values.size() == 1 && values[0] >= 0.0 &&
                   values[0] <= 2.0) {
            tuning->saturation_ = values[0];
        } else if (key == "depth" && values.size() == 1 && values[0] >= 0.0 && values[0] <= 0.5) {
            tuning->depth_ = values[0];
        } else if (key == "matrix" && values.size() == 11 && zone) {
            const auto parsed = matrix(2);
            if (parsed.empty()) return failed();
            auto& matrices = tuning->matrices_;
            if (!matrices.empty() && matrices.back().to > values[0]) return failed();
            matrices.push_back({values[0], values[1], parsed[0]});
        } else if (key == "matrix_dark" && values.size() == 9) {
            tuning->dark_matrix_ = matrix(0);
            if (tuning->dark_matrix_.empty()) return failed();
        } else if (key == "tone" && values.size() == tuning->tone_.size()) {
            std::copy(values.begin(), values.end(), tuning->tone_.begin());
            // From black to white, always rising.
            constexpr int kPoints = 256;
            double last = 0.0;
            for (int i = 1; i <= kPoints; ++i) {
                const double root = static_cast<double>(i) / kPoints;
                const double value = ToneCurve(tuning->tone_, root * root);
                if (!(value >= last)) return failed();
                last = value;
            }
            if (std::abs(last - 1.0) > 0.02) return failed();
        } else if (key == "lens" && values.size() == 2 + Rendering::kLensPoints && zone) {
            Plane plane;
            for (size_t i = 0; i < plane.size(); ++i) {
                if (values[2 + i] < 0.5 || values[2 + i] > 16.0) return failed();
                plane[i] = static_cast<float>(values[2 + i]);
            }
            auto& planes = tuning->lens_[color];
            if (!planes.empty() && planes.back().to > values[0]) return failed();
            planes.push_back({values[0], values[1], plane});
        } else if (key == "lens_dark" && values.size() == 1 && values[0] >= 0.0 &&
                   values[0] <= 1.0) {
            tuning->lens_dark_ = values[0];
        } else {
            return failed();
        }
    }
    const auto& lens = tuning->lens_;
    if (lens[0].empty() != lens[1].empty() || lens[1].empty() != lens[2].empty()) {
        LOG(ERROR) << "\"lens\" needs all three colours";
        return nullptr;
    }
    return tuning;
}

double Tuning::BlackLevel(double gain, double fallback) const {
    if (black_.empty()) return fallback;
    const double stops = Stops(gain);
    const auto above = black_.lower_bound(stops);
    if (above == black_.end()) return std::prev(above)->second;
    if (above == black_.begin()) return above->second;
    const auto below = std::prev(above);
    return below->second +
           (above->second - below->second) * (stops - below->first) / (above->first - below->first);
}

double Tuning::ColorTemperature(double red_gain, double blue_gain) {
    // Typical for a sensor behind an infrared filter; good enough to choose
    // between tables that differ little.
    constexpr std::pair<double, double> kPoints[] = {{0.25, 2300.0}, {0.42, 2850.0},
                                                     {0.75, 4000.0}, {1.00, 5000.0},
                                                     {1.35, 6500.0}, {2.50, 10000.0}};
    const double ratio = red_gain / std::max(blue_gain, 1e-3);
    if (ratio <= kPoints[0].first) return kPoints[0].second;
    for (size_t i = 1; i < std::size(kPoints); ++i) {
        const auto& [to, temperature] = kPoints[i];
        const auto& [from, previous] = kPoints[i - 1];
        if (ratio <= to) return previous + (temperature - previous) * Ramp(ratio, from, to);
    }
    return std::end(kPoints)[-1].second;
}

double Tuning::ReadoutMs(int height, double fps) const {
    const Readout* best = nullptr;
    for (const Readout& readout : readouts_) {
        // Rates are not always exact.
        if (readout.height != height || readout.fps * 1.01 < fps) continue;
        if (best == nullptr || readout.fps < best->fps) best = &readout;
    }
    return best != nullptr ? best->ms : 0.0;
}

Tuning::Chromaticity Tuning::Light(double temperature) const {
    const double mired = std::clamp(1e6 / temperature, white_.front().first, white_.back().first);
    size_t next = 1;
    while (next + 1 < white_.size() && white_[next].first < mired) ++next;
    const auto& [from, cold] = white_[next - 1];
    const auto& [to, warm] = white_[next];
    const double share = Ramp(mired, from, to);
    return {cold[0] + (warm[0] - cold[0]) * share, cold[1] + (warm[1] - cold[1]) * share};
}

Tuning::LightMatch Tuning::NearestLight(double red, double blue) const {
    LightMatch result = {white_.front().first, 0.0};
    // Squared.
    double nearest = std::numeric_limits<double>::max();
    for (size_t i = 1; i < white_.size(); ++i) {
        const auto& [from, cold] = white_[i - 1];
        const auto& [to, warm] = white_[i];
        const double dx = warm[0] - cold[0];
        const double dy = warm[1] - cold[1];
        const double length = std::max(dx * dx + dy * dy, 1e-9);
        const double share =
                std::clamp(((red - cold[0]) * dx + (blue - cold[1]) * dy) / length, 0.0, 1.0);
        const double x = red - cold[0] - share * dx;
        const double y = blue - cold[1] - share * dy;
        const double distance = x * x + y * y;
        if (distance >= nearest) continue;
        nearest = distance;
        // Less red and blue is more green.
        result = {from + (to - from) * share, x + y < 0.0 ? 1.0 : -1.0};
    }
    return {1e6 / result.temperature, std::sqrt(nearest) * result.green};
}

Tuning::Chromaticity Tuning::Limit(double red, double blue, double warmest, double coldest) const {
    const LightMatch match = NearestLight(red, blue);
    const Chromaticity on = Light(match.temperature);
    const Chromaticity to = Light(std::clamp(match.temperature, warmest, coldest));
    return {red + to[0] - on[0], blue + to[1] - on[1]};
}

template <typename T>
T Tuning::Mix(const std::vector<Zone<T>>& zones, double temperature) {
    size_t next = 0;
    while (next < zones.size() && zones[next].to < temperature) ++next;
    if (next == zones.size()) return zones.back().value;
    if (next == 0 || temperature >= zones[next].from) return zones[next].value;
    // Between two zones.
    const auto& below = zones[next - 1];
    const auto& above = zones[next];
    const double share = Ramp(temperature, below.to, above.from);
    T result = below.value;
    for (size_t i = 0; i < result.size(); ++i) {
        result[i] += static_cast<typename T::value_type>((above.value[i] - result[i]) * share);
    }
    return result;
}

Rendering Tuning::Render(double red_gain, double blue_gain, double gain, double total_gain,
                         int frame_width) const {
    Rendering result;
    const double temperature =
            has_white() ? NearestLight(-std::log(red_gain), -std::log(blue_gain)).temperature
                        : ColorTemperature(red_gain, blue_gain);
    const double dark = Ramp(total_gain, kBrightGain, kDarkGain);
    if (!matrices_.empty()) {
        result.ccm = Mix(matrices_, temperature);
        if (!dark_matrix_.empty()) {
            for (size_t i = 0; i < result.ccm.size(); ++i) {
                result.ccm[i] += (dark_matrix_[0][i] - result.ccm[i]) * dark;
            }
        }
    }
    // More colour is a matrix as well: away from the grey of the same brightness.
    // In the dark it would be more colourful noise.
    const double more = (saturation_ - 1.0) * (1.0 - dark);
    if (more != 0.0) {
        const auto matrix = result.ccm;
        for (int column = 0; column < 3; ++column) {
            const double grey = 0.2126 * matrix[column] + 0.7152 * matrix[3 + column] +
                                0.0722 * matrix[6 + column];
            for (int row = 0; row < 3; ++row) {
                result.ccm[3 * row + column] += more * (matrix[3 * row + column] - grey);
            }
        }
    }
    // From what it looks like to linear light.
    result.depth = static_cast<float>((1.0 - std::pow(1.0 - depth_, 2.2)) * (1.0 - dark));
    result.tone = tone_;
    for (auto& point : result.lens) point = {1.0f, 1.0f, 1.0f};
    if (!lens_[0].empty()) {
        // Less in the dark, where it brings out the noise of the corners.
        const auto power = static_cast<float>(1.0 + (lens_dark_ - 1.0) * dark);
        for (int color = 0; color < 3; ++color) {
            const Plane plane = Mix(lens_[color], temperature);
            for (int i = 0; i < Rendering::kLensPoints; ++i) {
                result.lens[i][color] = power < 1.0f ? std::pow(plane[i], power) : plane[i];
            }
        }
    }
    // Modes show the same width with more or fewer pixels, the latter being the
    // mean of several of them.
    const double share = frame_width > 0 && noise_width_ > 0.0 ? frame_width / noise_width_ : 1.0;
    result.noise_shot = noise_shot_ * share * share * gain;
    result.noise_read = noise_floor_ + noise_read_ * share * share * gain * gain;
    // The noisier, the more it takes.
    const double stops = Stops(total_gain * share);
    result.max_frames = static_cast<int>(std::lround(std::clamp(4.0 + 2.5 * stops, 4.0, 16.0)));
    result.smoothing = static_cast<float>(std::clamp(0.35 + 0.13 * stops, 0.35, 0.95));
    result.sharpen = static_cast<float>(std::clamp(0.7 - 0.1 * stops, 0.15, 0.7));
    return result;
}

}  // namespace aidl::android::hardware::camera::mainline
