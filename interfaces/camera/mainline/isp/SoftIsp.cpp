/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Isp"

#include "isp/SoftIsp.h"

#include <algorithm>
#include <cmath>

#include <android-base/logging.h>
#include <libyuv/convert.h>

namespace aidl::android::hardware::camera::mainline {

namespace {

// Statistics come from every kStatsStep-th 2x2 block in both directions.
constexpr uint32_t kStatsStep = 4;
// Samples at or above this fraction of the white level count as clipped.
constexpr double kClipped = 0.95;
// Block luminance histogram bins for the highlight percentile.
constexpr int kHistogramBins = 64;
// Blocks outside this linear range do not vote for white balance.
constexpr double kAwbMin = 0.01;
constexpr double kAwbMax = 0.90;

double SrgbGamma(double linear) {
    return linear <= 0.0031308 ? 12.92 * linear : 1.055 * std::pow(linear, 1.0 / 2.4) - 0.055;
}

const std::vector<uint8_t>& GammaTable() {
    // The gamma curve, sampled finely enough for 12 bit input.
    static const std::vector<uint8_t> table = [] {
        std::vector<uint8_t> result(4096);
        for (size_t i = 0; i < result.size(); ++i) {
            result[i] = static_cast<uint8_t>(
                    std::lround(255.0 * SrgbGamma(static_cast<double>(i) / (result.size() - 1))));
        }
        return result;
    }();
    return table;
}

int Reflect(int i, int n) {
    return i < 0 ? -i : i >= n ? 2 * n - 2 - i : i;
}

double MapHighlight(double linear, bool still) {
    if (!still || linear <= 0.8) return std::clamp(linear, 0.0, 1.0);
    const double headroom = std::max(1.2 - linear, 0.0);
    return 1.0 - 1.25 * headroom * headroom;
}

// Preserve a strong edge by interpolating green along its smoother axis.
template <bool still, typename T>
int Green(int left, int right, int up, int down) {
    if constexpr (still) {
        constexpr int threshold = sizeof(T) == 1 ? 12 : 3072;
        const int dx = std::abs(left - right);
        const int dy = std::abs(up - down);
        if (dx > 2 * dy + threshold) return (up + down + 1) / 2;
        if (dy > 2 * dx + threshold) return (left + right + 1) / 2;
    }
    return (left + right + up + down + 2) / 4;
}

// Keep the original previous row so the filter is independent of scan direction.
void FilterPlane(uint8_t* pixels, int stride, int width, int height, int noise, bool sharpen) {
    if (width < 3 || height < 3) return;
    std::vector<uint8_t> previous(pixels, pixels + width);
    for (int y = 1; y < height - 1; ++y) {
        auto* row = pixels + static_cast<size_t>(y) * stride;
        int left = row[0];
        for (int x = 1; x < width - 1; ++x) {
            const int center = row[x];
            const int right = row[x + 1];
            const int up = previous[x];
            const int down = row[stride + x];
            previous[x] = center;
            const int average = (up + down + left + right + 2) / 4;
            const int detail = center - average;
            const int low = std::min({left, right, up, down});
            const int high = std::max({left, right, up, down});
            if (noise && high - low <= 2 * noise && std::abs(detail) <= noise) {
                row[x] = (center + average + 1) / 2;
            } else if (sharpen && std::abs(detail) >= 4 && center > low && center < high) {
                row[x] = std::clamp(center + std::clamp(detail / 4, -4, 4), low, high);
            }
            left = center;
        }
    }
}

// With `ccm` (fixed point, x1024) the samples are linear
// 16 bit and gamma is applied after the matrix.
template <bool still, typename T>
void Demosaic(const T* mosaic, int width, int height, const BayerFormat& format,
              const std::array<int32_t, 9>* ccm, uint8_t* argb) {
    const auto& gamma = GammaTable();
    for (int y = 0; y < height; ++y) {
        const T* up = mosaic + static_cast<size_t>(Reflect(y - 1, height)) * width;
        const T* mid = mosaic + static_cast<size_t>(y) * width;
        const T* down = mosaic + static_cast<size_t>(Reflect(y + 1, height)) * width;
        uint8_t* out = argb + static_cast<size_t>(y) * width * 4;
        for (int x = 0; x < width; ++x) {
            const int left = Reflect(x - 1, width);
            const int right = Reflect(x + 1, width);
            const int center = mid[x];
            const int horizontal = (mid[left] + mid[right] + 1) >> 1;
            const int vertical = (up[x] + down[x] + 1) >> 1;
            int rgb[3];
            switch (format.ColorAt(x, y)) {
                case BayerColor::kRed:
                    rgb[0] = center;
                    rgb[1] = Green<still, T>(mid[left], mid[right], up[x], down[x]);
                    rgb[2] = (up[left] + up[right] + down[left] + down[right] + 2) >> 2;
                    break;
                case BayerColor::kBlue:
                    rgb[2] = center;
                    rgb[1] = Green<still, T>(mid[left], mid[right], up[x], down[x]);
                    rgb[0] = (up[left] + up[right] + down[left] + down[right] + 2) >> 2;
                    break;
                case BayerColor::kGreenRed:
                    // Red to the left and right, blue above and below.
                    rgb[1] = center;
                    rgb[0] = horizontal;
                    rgb[2] = vertical;
                    break;
                case BayerColor::kGreenBlue:
                default:
                    rgb[1] = center;
                    rgb[2] = horizontal;
                    rgb[0] = vertical;
                    break;
            }
            if (ccm != nullptr) {
                int corrected[3];
                for (int channel = 0; channel < 3; ++channel) {
                    const int64_t value = static_cast<int64_t>((*ccm)[3 * channel]) * rgb[0] +
                                          static_cast<int64_t>((*ccm)[3 * channel + 1]) * rgb[1] +
                                          static_cast<int64_t>((*ccm)[3 * channel + 2]) * rgb[2];
                    corrected[channel] = gamma[std::clamp<int64_t>(value >> 10, 0, 65535) >> 4];
                }
                rgb[0] = corrected[0];
                rgb[1] = corrected[1];
                rgb[2] = corrected[2];
            }
            out[4 * x] = static_cast<uint8_t>(rgb[2]);
            out[4 * x + 1] = static_cast<uint8_t>(rgb[1]);
            out[4 * x + 2] = static_cast<uint8_t>(rgb[0]);
            out[4 * x + 3] = 255;
        }
    }
}

}  // namespace

void SoftIsp::BuildLuts(const BayerFormat& bayer, const IspParams& params, bool still) {
    if (lut_params_ == params && lut_bits_ == bayer.bits && lut_still_ == still) return;
    lut_still_ = still;
    const int size = 1 << bayer.bits;
    const int white = size - 1;
    const int black = std::clamp(black_level_.value_or(16 << (bayer.bits - 8)), 0, white - 1);
    const auto& gamma = GammaTable();

    const double gains[4] = {params.red_gain * params.digital_gain, params.digital_gain,
                             params.digital_gain, params.blue_gain * params.digital_gain};
    for (int color = 0; color < 4; ++color) {
        const double scale = gains[color] / (white - black);
        if (ccm_.has_value()) {
            auto& lut = linear_luts_[color];
            lut.resize(size);
            for (int value = 0; value < size; ++value) {
                const double linear = MapHighlight((value - black) * scale, still);
                lut[value] = static_cast<uint16_t>(std::lround(linear * 65535.0));
            }
        } else {
            auto& lut = luts_[color];
            lut.resize(size);
            for (int value = 0; value < size; ++value) {
                const double linear = MapHighlight((value - black) * scale, still);
                lut[value] = gamma[static_cast<size_t>(linear * (gamma.size() - 1) + 0.5)];
            }
        }
    }
    lut_params_ = params;
    lut_bits_ = bayer.bits;
}

bool SoftIsp::Process(const CaptureFormat& format, const CapturedFrame& frame,
                      const IspParams& params, I420Image* out, double still_gain) {
    stats_ = {};
    const auto bayer = GetBayerFormat(format.fourcc);
    if (!bayer.has_value() || frame.error || frame.planes.size() != 1 ||
        format.planes.size() != 1) {
        return false;
    }
    // Whole 2x2 blocks only.
    const uint32_t width = format.width & ~1u;
    const uint32_t height = format.height & ~1u;
    if (width < 2 || height < 2) return false;
    const uint32_t row_bytes = bayer->RowBytes(width);
    const uint32_t stride = std::max(format.planes[0].bytes_per_line, row_bytes);
    const size_t needed = static_cast<size_t>(stride) * (height - 1) + row_bytes;
    if (!frame.planes[0].data || frame.planes[0].bytes_used < needed) {
        LOG(DEBUG) << "dropping short raw frame " << frame.sequence << " ("
                   << frame.planes[0].bytes_used << " of " << needed << " bytes)";
        return false;
    }

    const bool still = still_gain > 0.0;
    BuildLuts(*bayer, params, still);
    const int white = (1 << bayer->bits) - 1;
    const int black = std::clamp(black_level_.value_or(16 << (bayer->bits - 8)), 0, white - 1);
    const int clipped = static_cast<int>(white * kClipped);
    const double range = white - black;

    row_.resize(width);
    if (ccm_.has_value()) {
        linear_mosaic_.resize(static_cast<size_t>(width) * height);
    } else {
        mosaic_.resize(static_cast<size_t>(width) * height);
    }
    double sums[4] = {};
    double awb_sums[4] = {};
    uint64_t samples = 0;
    uint64_t clipped_samples = 0;
    uint64_t blocks = 0;
    uint64_t awb_blocks = 0;
    uint64_t histogram[kHistogramBins] = {};
    double block_sum = 0.0;
    double weighted_sum = 0.0;
    double weight_total = 0.0;
    for (uint32_t y = 0; y < height; ++y) {
        UnpackBayerRow(*bayer, frame.planes[0].data + static_cast<size_t>(y) * stride, width,
                       row_.data());
        if (ccm_.has_value()) {
            uint16_t* dst = linear_mosaic_.data() + static_cast<size_t>(y) * width;
            const auto& even = linear_luts_[static_cast<int>(bayer->ColorAt(0, y))];
            const auto& odd = linear_luts_[static_cast<int>(bayer->ColorAt(1, y))];
            for (uint32_t x = 0; x < width; x += 2) {
                dst[x] = even[row_[x]];
                dst[x + 1] = odd[row_[x + 1]];
            }
        } else {
            uint8_t* dst = mosaic_.data() + static_cast<size_t>(y) * width;
            const auto& even = luts_[static_cast<int>(bayer->ColorAt(0, y))];
            const auto& odd = luts_[static_cast<int>(bayer->ColorAt(1, y))];
            for (uint32_t x = 0; x < width; x += 2) {
                dst[x] = even[row_[x]];
                dst[x + 1] = odd[row_[x + 1]];
            }
        }

        if ((y / 2) % kStatsStep != 0) continue;
        for (uint32_t x = 0; x < width; x += 2 * kStatsStep) {
            for (uint32_t dx = 0; dx < 2; ++dx) {
                const int value = row_[x + dx];
                sums[static_cast<int>(bayer->ColorAt(x + dx, y))] += std::max(value - black, 0);
                clipped_samples += value >= clipped;
                ++samples;
            }
        }
        if (y % 2 == 0) {
            stats_row_ = row_;
            continue;
        }
        for (uint32_t x = 0; x < width; x += 2 * kStatsStep) {
            const int values[4] = {stats_row_[x], stats_row_[x + 1], row_[x], row_[x + 1]};
            const BayerColor colors[4] = {bayer->ColorAt(x, y - 1), bayer->ColorAt(x + 1, y - 1),
                                          bayer->ColorAt(x, y), bayer->ColorAt(x + 1, y)};
            double linear[4];
            double luminance = 0.0;
            bool awb = true;
            for (int i = 0; i < 4; ++i) {
                linear[i] = std::max(values[i] - black, 0) / range;
                luminance += linear[i] / 4.0;
                awb = awb && linear[i] >= kAwbMin && linear[i] <= kAwbMax;
            }
            ++blocks;
            block_sum += luminance;
            const double cx = std::abs(static_cast<double>(x + 1) - width / 2.0) / (width / 2.0);
            const double cy = std::abs(static_cast<double>(y) - height / 2.0) / (height / 2.0);
            const double weight = 1.0 + 2.0 * (1.0 - cx * cx) * (1.0 - cy * cy);
            weighted_sum += weight * luminance;
            weight_total += weight;
            histogram[std::min(static_cast<int>(luminance * kHistogramBins), kHistogramBins - 1)]++;
            if (awb) {
                ++awb_blocks;
                for (int i = 0; i < 4; ++i) {
                    awb_sums[static_cast<int>(colors[i])] += std::max(values[i] - black, 0);
                }
            }
        }
    }
    if (samples > 0) {
        // A quarter of the samples are red, a quarter blue, half green.
        const double quarter = samples / 4.0;
        stats_.valid = true;
        stats_.red = sums[static_cast<int>(BayerColor::kRed)] / quarter / range;
        stats_.blue = sums[static_cast<int>(BayerColor::kBlue)] / quarter / range;
        stats_.green = (sums[static_cast<int>(BayerColor::kGreenRed)] +
                        sums[static_cast<int>(BayerColor::kGreenBlue)]) /
                       (2 * quarter) / range;
        stats_.saturated = static_cast<double>(clipped_samples) / samples;
    }
    if (blocks > 0 && block_sum > 0.0) {
        stats_.metering_weight =
                std::clamp((weighted_sum / weight_total) / (block_sum / blocks), 0.6, 1.7);
        uint64_t above = 0;
        for (int bin = kHistogramBins - 1; bin >= 0; --bin) {
            above += histogram[bin];
            if (above * 100 >= blocks * 3) {
                stats_.highlight = (bin + 1.0) / kHistogramBins;
                break;
            }
        }
    }
    if (awb_blocks >= 16 && awb_blocks * 100 >= blocks) {
        stats_.awb_red = awb_sums[static_cast<int>(BayerColor::kRed)] / awb_blocks / range;
        stats_.awb_blue = awb_sums[static_cast<int>(BayerColor::kBlue)] / awb_blocks / range;
        stats_.awb_green = (awb_sums[static_cast<int>(BayerColor::kGreenRed)] +
                            awb_sums[static_cast<int>(BayerColor::kGreenBlue)]) /
                           (2.0 * awb_blocks) / range;
    }

    argb_.resize(static_cast<size_t>(width) * height * 4);
    const int w = static_cast<int>(width);
    const int h = static_cast<int>(height);
    const auto demosaic = [&](const auto* pixels, const std::array<int32_t, 9>* matrix) {
        if (still) {
            Demosaic<true>(pixels, w, h, *bayer, matrix, argb_.data());
        } else {
            Demosaic<false>(pixels, w, h, *bayer, matrix, argb_.data());
        }
    };
    if (ccm_.has_value()) {
        std::array<int32_t, 9> fixed;
        for (size_t i = 0; i < fixed.size(); ++i) {
            fixed[i] = static_cast<int32_t>(std::lround((*ccm_)[i] * 1024.0));
        }
        demosaic(linear_mosaic_.data(), &fixed);
    } else {
        demosaic(mosaic_.data(), nullptr);
    }

    out->Resize(w, h);
    out->full_range = false;
    if (libyuv::ARGBToI420(argb_.data(), w * 4, out->y(), out->y_stride(), out->u(),
                           out->uv_stride(), out->v(), out->uv_stride(), w, h) != 0) {
        return false;
    }

    if (still) {
        const int noise = static_cast<int>(std::clamp(std::log2(still_gain) * 3.0, 0.0, 12.0));
        FilterPlane(out->y(), out->y_stride(), w, h, noise, still_gain < 2.0);
        if (noise > 0) {
            for (auto* plane : {out->u(), out->v()}) {
                FilterPlane(plane, out->uv_stride(), w / 2, h / 2, noise + 4, false);
            }
        }
    }

    if (!ccm_.has_value()) {
        static const std::array<uint8_t, 256> kChroma = [] {
            std::array<uint8_t, 256> table;
            for (int i = 0; i < 256; ++i) {
                table[i] = static_cast<uint8_t>(std::clamp(
                        static_cast<int>(std::lround(128 + (i - 128) * kSaturation)), 16, 240));
            }
            return table;
        }();
        const size_t chroma = static_cast<size_t>(out->uv_stride()) * ((h + 1) / 2);
        for (uint8_t* plane : {out->u(), out->v()}) {
            for (size_t i = 0; i < chroma; ++i) plane[i] = kChroma[plane[i]];
        }
    }
    return true;
}

void DemosaicBilinear(const uint8_t* mosaic, int width, int height, const BayerFormat& format,
                      uint8_t* argb) {
    Demosaic<false>(mosaic, width, height, format, nullptr, argb);
}

}  // namespace aidl::android::hardware::camera::mainline
