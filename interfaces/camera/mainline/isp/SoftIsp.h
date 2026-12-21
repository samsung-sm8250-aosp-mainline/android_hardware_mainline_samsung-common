/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <vector>

#include "convert/Image.h"
#include "isp/BayerFormat.h"
#include "v4l2/VideoDevice.h"

namespace aidl::android::hardware::camera::mainline {

// Statistics of a raw frame, gathered on a grid of 2x2 blocks: mean linear
// values (0-1, black level removed, before any gain) per colour, and the
// fraction of clipped samples.
struct IspStats {
    bool valid = false;
    double red = 0.0;
    double green = 0.0;
    double blue = 0.0;
    double saturated = 0.0;
    // Means over blocks that are neither clipped nor near black, for AWB;
    // zero when too few such blocks.
    double awb_red = 0.0;
    double awb_green = 0.0;
    double awb_blue = 0.0;
    // Center-weighted block luminance over the plain mean, for AE metering.
    double metering_weight = 1.0;
    // 97th percentile block luminance, for AE highlight protection.
    double highlight = 0.0;
};

// What 3A tells the ISP to apply.
struct IspParams {
    double red_gain = 1.0;
    double blue_gain = 1.0;
    double digital_gain = 1.0;

    bool operator==(const IspParams&) const = default;
};

// A minimal ISP on the CPU for sensors that only deliver raw Bayer data:
//   1. black level, white balance and digital gain: one lookup table per
//      Bayer colour, from the raw sample to sRGB gamma 8 bit, or to linear
//      16 bit when a colour correction matrix is set;
//   2. demosaicing to RGB, then the matrix in the linear domain
//      and gamma, when set;
//   3. RGB to I420 (BT.601), with a little extra saturation when there is
//      no colour correction matrix.
// Positive still_gain enables edge-aware interpolation and spatial filtering.
class SoftIsp {
  public:
    // Saturation applied to the chroma planes.
    static constexpr double kSaturation = 1.25;

    // `black_level` in the sensor's bit depth; nullopt: 16 at 8 bit (64 at
    // 10 bit), common to most sensors. `ccm` is a row-major 3x3 colour
    // correction matrix for white-balanced linear RGB.
    explicit SoftIsp(std::optional<int> black_level = std::nullopt,
                     std::optional<std::array<double, 9>> ccm = std::nullopt)
        : black_level_(black_level), ccm_(ccm) {}

    // Processes one frame of `format` (a Bayer format, see IsIspPixelFormat())
    // into `out`, and gathers its statistics. False if the frame is unusable.
    bool Process(const CaptureFormat& format, const CapturedFrame& frame, const IspParams& params,
                 I420Image* out, double still_gain = 0.0);

    const IspStats& stats() const { return stats_; }

  private:
    void BuildLuts(const BayerFormat& bayer, const IspParams& params, bool still);

    const std::optional<int> black_level_;
    const std::optional<std::array<double, 9>> ccm_;
    IspStats stats_;

    // Lookup tables by BayerColor, and what they were built for. With a
    // matrix the tables are linear 16 bit instead of gamma 8 bit.
    std::array<std::vector<uint8_t>, 4> luts_;
    std::array<std::vector<uint16_t>, 4> linear_luts_;
    std::optional<IspParams> lut_params_;
    int lut_bits_ = 0;
    bool lut_still_ = false;

    std::vector<uint16_t> row_;
    std::vector<uint16_t> stats_row_;
    // The frame after the lookup tables, one sample per pixel.
    std::vector<uint8_t> mosaic_;
    std::vector<uint16_t> linear_mosaic_;
    // Demosaiced, libyuv ARGB (B, G, R, A in memory).
    std::vector<uint8_t> argb_;
};

// Demosaics an 8 bit Bayer mosaic of even width and height (at least 2x2)
// into libyuv ARGB. Exposed for the unit tests.
void DemosaicBilinear(const uint8_t* mosaic, int width, int height, const BayerFormat& format,
                      uint8_t* argb);

}  // namespace aidl::android::hardware::camera::mainline
