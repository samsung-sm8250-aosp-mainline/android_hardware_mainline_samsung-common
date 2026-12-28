/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace aidl::android::hardware::camera::mainline {

// How the software ISP develops a frame, for the light it was taken in.
struct Rendering {
    static constexpr int kLensWidth = 17;
    static constexpr int kLensHeight = 13;
    static constexpr int kLensPoints = kLensWidth * kLensHeight;

    // Row-major colour correction matrix for white-balanced linear RGB.
    std::array<double, 9> ccm = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    // See ToneCurve(). Close to the gamma of sRGB.
    std::array<double, 7> tone = {0.2082, -9.4184, 574.8905, 226.4899, -7.9697, 472.6265, 326.52};
    // Red, green and blue gains over the whole sensor, from the top left.
    std::array<std::array<float, 3>, kLensPoints> lens;
    // Variance of a sample above the black level, both in the sensor's units,
    // with the analogue gain included.
    double noise_shot = 0.0;  // per unit of signal
    double noise_read = 0.0;
    // Frames to average at most.
    int max_frames = 1;
    // 0-1, how much to smooth brightness; colour always is.
    float smoothing = 0.5f;
    float sharpen = 0.0f;
    // How much darker colours get than grey, as a share of linear light. Only on the GPU.
    float depth = 0.0f;
};

// The output for `linear` light, both 0-1. With x as its square root:
// (t0 x + t1 x^2 + t2 x^3 + t3 x^4) / (1 + t4 x + t5 x^2 + t6 x^3).
double ToneCurve(const std::array<double, 7>& tone, double linear);

// The calibration of a sensor and its lens, from a text file of the device; see
// README.md for the format. Everything it leaves out has a neutral default.
class Tuning {
  public:
    // Null when there is no usable file.
    static std::unique_ptr<Tuning> Load(const std::string& path);
    static std::unique_ptr<Tuning> Parse(const std::string& text);

    bool has_ccm() const { return !matrices_.empty(); }
    // Milliseconds it takes to read all rows of a mode, at up to this frame rate;
    // 0 when the length of its frames and of their blanking tell.
    double ReadoutMs(int height, double fps) const;

    // How the sensor sees white in the light of the sun and of lamps: the
    // logarithms of red / green and of blue / green.
    using Chromaticity = std::array<double, 2>;
    struct LightMatch {
        double temperature;  // Kelvin, of the nearest light
        double green;        // distance from it; negative when purple
    };
    bool has_white() const { return white_.size() > 1; }
    // Only with has_white().
    Chromaticity Light(double temperature) const;
    LightMatch NearestLight(double red, double blue) const;
    // Brings a colour back to those of light from `coldest` down to `warmest`.
    Chromaticity Limit(double red, double blue, double warmest, double coldest) const;
    // The black level at 10 bit, or `fallback` when not known.
    double BlackLevel(double gain, double fallback) const;
    // `red_gain` and `blue_gain` are those of the white balance, `gain` is the
    // analogue one and `total_gain` includes the digital one. `frame_width` is
    // that of the raw frame, 0 for the one that the noise was measured in.
    Rendering Render(double red_gain, double blue_gain, double gain, double total_gain,
                     int frame_width = 0) const;

    // Rough colour temperature, in Kelvin, of the light that needs these white
    // balance gains.
    static double ColorTemperature(double red_gain, double blue_gain);

  private:
    template <typename T>
    struct Zone {
        double from;
        double to;
        T value;
    };
    using Matrix = std::array<double, 9>;
    using Plane = std::array<float, Rendering::kLensPoints>;

    template <typename T>
    static T Mix(const std::vector<Zone<T>>& zones, double temperature);

    // By gain.
    std::map<double, double> black_;
    // By colour temperature; interpolated in between.
    std::vector<Zone<Matrix>> matrices_;
    std::vector<Matrix> dark_matrix_;  // none or one
    // The same as (1e6 / Kelvin, Chromaticity), from the coldest light.
    std::vector<std::pair<double, Chromaticity>> white_;
    struct Readout {
        int height;
        double fps;
        double ms;
    };
    std::vector<Readout> readouts_;
    double saturation_ = 1.0;
    double depth_ = 0.0;
    std::array<std::vector<Zone<Plane>>, 3> lens_;
    double lens_dark_ = 1.0;
    std::array<double, 7> tone_ = Rendering().tone;
    double noise_shot_ = 0.1;
    double noise_read_ = 0.05;
    double noise_floor_ = 0.3;
    double noise_width_ = 0.0;
};

}  // namespace aidl::android::hardware::camera::mainline
