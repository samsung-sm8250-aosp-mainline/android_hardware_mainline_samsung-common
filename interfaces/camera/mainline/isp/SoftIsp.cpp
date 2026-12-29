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

// Statistics come from every n-th 2x2 block in both directions: 4th up to this
// width, then 8th. They need as many blocks of a large frame as of a small one.
constexpr int kMaxFineStatsWidth = 2048;
// Samples at or above this fraction of the white level count as clipped.
constexpr double kClipped = 0.95;
// Block luminance histogram bins for the highlight percentile.
constexpr int kHistogramBins = 64;
// Blocks outside this linear range do not vote for white balance.
constexpr double kAwbMin = 0.01;
constexpr double kAwbMax = 0.90;
// Blocks per zone, each way.
constexpr int kZoneBlocks = 8;
// Clipped samples a zone may have.
constexpr int kMaxZoneClipped = 3;
// Zones with less green light than this, or than this many times the noise, say
// nothing about the colour of white.
constexpr double kZoneMin = 0.003;
constexpr double kZoneMinNoise = 5.0;
// Share of the zones that are the darkest parts.
constexpr double kDarkZones = 0.005;
// Of the time between two frames, for the GPU. The rest is for the copies.
constexpr double kGpuShare = 0.8;
// Down to this scale the edges are cut off instead, on the GPU: that is faster,
// and sharper.
constexpr double kMinCutScale = 0.94;
// Rows of blocks to measure the sharpness in.
constexpr int kMaxSharpnessRows = 400;
// The brightest parts of a frame: the share of it that may be brighter, and the pixels
// from one block that is looked at to the next one.
constexpr double kBrightestShare = 0.001;
constexpr int kBrightestStep = 16;
// To compare the light in two frames: the pixels from one sample to the next, below what
// they have to be, how bright both together, and how many of them it takes.
constexpr int kLightStep = 32;
constexpr float kMostLight = 0.8f;
constexpr float kLeastLight = 0.04f;
constexpr int kLeastSamples = 40;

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

// Rows of the output each chunk of work covers. Small enough for the
// intermediate rows to stay in the L2 cache.
constexpr int kChunkRows = 16;
// Samples kept left and right of a strip, for interpolating at its borders.
constexpr int kPadding = 4;
// Say of the whole frame in metering, when that is of a part of it.
constexpr double kFrameWeight = 0.1;

int ChunkCount(int rows, int chunk_rows) {
    return (rows + chunk_rows - 1) / chunk_rows;
}

// One sample of a row, without unpacking the row.
int SampleAt(const BayerFormat& format, const uint8_t* row, int x) {
    switch (format.packing) {
        case BayerPacking::k8:
            return row[x];
        case BayerPacking::k16:
            return (row[2 * x] | (row[2 * x + 1] << 8)) & ((1 << format.bits) - 1);
        case BayerPacking::kMipi10: {
            const uint8_t* group = row + (x / 4) * 5;
            return (group[x % 4] << 2) | ((group[4] >> (2 * (x % 4))) & 3);
        }
        case BayerPacking::kMipi12: {
            const uint8_t* group = row + (x / 2) * 3;
            return (group[x % 2] << 4) | ((group[2] >> (4 * (x % 2))) & 0xf);
        }
    }
    return 0;
}

void WritePixel(int red, int green, int blue, const std::array<int32_t, 9>* ccm,
                const uint8_t* gamma, uint8_t* out) {
    if (ccm != nullptr) {
        const auto correct = [&](int channel) {
            const int64_t value = static_cast<int64_t>((*ccm)[3 * channel]) * red +
                                  static_cast<int64_t>((*ccm)[3 * channel + 1]) * green +
                                  static_cast<int64_t>((*ccm)[3 * channel + 2]) * blue;
            return gamma[std::clamp<int64_t>(value >> 10, 0, 65535) >> 4];
        };
        const int corrected[3] = {correct(0), correct(1), correct(2)};
        red = corrected[0];
        green = corrected[1];
        blue = corrected[2];
    }
    out[0] = static_cast<uint8_t>(blue);
    out[1] = static_cast<uint8_t>(green);
    out[2] = static_cast<uint8_t>(red);
    out[3] = 255;
}

// Demosaics a row of even width. The rows must be readable from -1 to `width`.
// With `matrix` the samples are linear 16 bit, and gamma is applied after it.
template <bool still, bool matrix, bool green_first, bool red_row, typename T>
void DemosaicRow(const T* __restrict up, const T* __restrict mid, const T* __restrict down,
                 int width, const std::array<int32_t, 9>* ccm, const uint8_t* gamma,
                 uint8_t* __restrict out) {
    const auto* applied = matrix ? ccm : nullptr;
    for (int x = 0; x < width; x += 2) {
        {
            // A green sample: its row's colour beside it, the other one above.
            const int g = green_first ? x : x + 1;
            const int beside = (mid[g - 1] + mid[g + 1] + 1) >> 1;
            const int above = (up[g] + down[g] + 1) >> 1;
            WritePixel(red_row ? beside : above, mid[g], red_row ? above : beside, applied, gamma,
                       out + 4 * g);
        }
        {
            const int c = green_first ? x + 1 : x;
            const int green = Green<still, T>(mid[c - 1], mid[c + 1], up[c], down[c]);
            const int other = (up[c - 1] + up[c + 1] + down[c - 1] + down[c + 1] + 2) >> 2;
            WritePixel(red_row ? mid[c] : other, green, red_row ? other : mid[c], applied, gamma,
                       out + 4 * c);
        }
    }
}

template <bool still, bool matrix, typename T>
void DemosaicRow(const T* up, const T* mid, const T* down, int width, const BayerFormat& format,
                 int y, const std::array<int32_t, 9>* ccm, const uint8_t* gamma, uint8_t* out) {
    const BayerColor first = format.ColorAt(0, y);
    const BayerColor second = format.ColorAt(1, y);
    const bool green_first =
            first == BayerColor::kGreenRed || first == BayerColor::kGreenBlue;
    const bool red_row = first == BayerColor::kRed || second == BayerColor::kRed;
    if (green_first) {
        if (red_row) {
            DemosaicRow<still, matrix, true, true>(up, mid, down, width, ccm, gamma, out);
        } else {
            DemosaicRow<still, matrix, true, false>(up, mid, down, width, ccm, gamma, out);
        }
    } else if (red_row) {
        DemosaicRow<still, matrix, false, true>(up, mid, down, width, ccm, gamma, out);
    } else {
        DemosaicRow<still, matrix, false, false>(up, mid, down, width, ccm, gamma, out);
    }
}

const std::array<uint8_t, 256>& SaturationTable() {
    static const std::array<uint8_t, 256> table = [] {
        std::array<uint8_t, 256> result;
        for (int i = 0; i < 256; ++i) {
            result[i] = static_cast<uint8_t>(std::clamp(
                    static_cast<int>(std::lround(128 + (i - 128) * SoftIsp::kSaturation)), 16,
                    240));
        }
        return result;
    }();
    return table;
}

void Saturate(I420Image* image, int first_row, int rows) {
    const auto& table = SaturationTable();
    for (uint8_t* plane : {image->u(), image->v()}) {
        uint8_t* pixels = plane + static_cast<size_t>(first_row) * image->uv_stride();
        const size_t count = static_cast<size_t>(rows) * image->uv_stride();
        for (size_t i = 0; i < count; ++i) pixels[i] = table[pixels[i]];
    }
}

// Converts `rows` (even) rows of ARGB to rows of `out` from `first_row` (even).
void StoreRows(const uint8_t* argb, int width, int first_row, int rows, I420Image* out) {
    const size_t chroma = static_cast<size_t>(first_row / 2) * out->uv_stride();
    libyuv::ARGBToI420(argb, width * 4,
                       out->y() + static_cast<size_t>(first_row) * out->y_stride(),
                       out->y_stride(), out->u() + chroma, out->uv_stride(), out->v() + chroma,
                       out->uv_stride(), width, rows);
}

}  // namespace

void SoftIsp::Develop(const IspParams& params, const IspOptions& options, int frame_width) {
    static const Tuning kNeutral;
    const Tuning& tuning = tuning_ != nullptr ? *tuning_ : kNeutral;
    rendering_ = tuning.Render(params.red_gain, params.blue_gain, options.analogue_gain,
                               options.gain, frame_width);
    if (ccm_.has_value()) rendering_.ccm = *ccm_;
    has_ccm_ = ccm_.has_value() || tuning.has_ccm();
}

void SoftIsp::BuildLuts(const BayerFormat& bayer, double black, const IspParams& params,
                        bool still) {
    if (gamma_.empty() || gamma_tone_ != rendering_.tone) {
        // Sampled finely enough for 12 bit input.
        gamma_.resize(4096);
        for (size_t i = 0; i < gamma_.size(); ++i) {
            const double out =
                    ToneCurve(rendering_.tone, static_cast<double>(i) / (gamma_.size() - 1));
            gamma_[i] = static_cast<uint8_t>(std::lround(255.0 * std::clamp(out, 0.0, 1.0)));
        }
        gamma_tone_ = rendering_.tone;
        lut_params_.reset();
    }
    if (lut_params_ == params && lut_bits_ == bayer.bits && lut_black_ == black &&
        lut_linear_ == has_ccm_ && lut_still_ == still) {
        return;
    }
    const int size = 1 << bayer.bits;
    const int white = size - 1;
    const double gains[4] = {params.red_gain * params.digital_gain, params.digital_gain,
                             params.digital_gain, params.blue_gain * params.digital_gain};
    // White stays white.
    const double open =
            1.0 / (1.0 - std::max({params.black[0], params.black[1], params.black[2], 0.0}));
    for (int color = 0; color < 4; ++color) {
        const double scale = gains[color] / (white - black);
        const double veil = params.black[(color + 1) / 2];
        const auto light = [&](int value) {
            return MapHighlight(((value - black) * scale - veil) * open, still);
        };
        if (has_ccm_) {
            auto& lut = linear_luts_[color];
            lut.resize(size);
            for (int value = 0; value < size; ++value) {
                const double linear = light(value);
                lut[value] = static_cast<uint16_t>(std::lround(linear * 65535.0));
            }
        } else {
            auto& lut = luts_[color];
            lut.resize(size);
            for (int value = 0; value < size; ++value) {
                const double linear = light(value);
                lut[value] = gamma_[static_cast<size_t>(linear * (gamma_.size() - 1) + 0.5)];
            }
        }
    }
    lut_params_ = params;
    lut_bits_ = bayer.bits;
    lut_black_ = black;
    lut_linear_ = has_ccm_;
    lut_still_ = still;
}

std::optional<SoftIsp::Source> SoftIsp::MakeSource(const CaptureFormat& format,
                                                   const CapturedFrame& frame,
                                                   double analogue_gain) const {
    const auto bayer = GetBayerFormat(format.fourcc);
    if (!bayer.has_value() || frame.error || frame.planes.size() != 1 ||
        format.planes.size() != 1) {
        return std::nullopt;
    }
    // Whole 2x2 blocks only.
    const uint32_t width = format.width & ~1u;
    const uint32_t height = format.height & ~1u;
    if (width < 2 || height < 2) return std::nullopt;
    const uint32_t row_bytes = bayer->RowBytes(width);
    const uint32_t stride = std::max(format.planes[0].bytes_per_line, row_bytes);
    const size_t needed = static_cast<size_t>(stride) * (height - 1) + row_bytes;
    if (!frame.planes[0].data || frame.planes[0].bytes_used < needed) {
        LOG(DEBUG) << "dropping short raw frame " << frame.sequence << " ("
                   << frame.planes[0].bytes_used << " of " << needed << " bytes)";
        return std::nullopt;
    }
    const int white = (1 << bayer->bits) - 1;
    const double unit = std::exp2(bayer->bits - 10);
    double black = 64.0 * unit;
    if (black_level_.has_value()) {
        black = *black_level_;
    } else if (tuning_ != nullptr) {
        black = tuning_->BlackLevel(analogue_gain, 64.0) * unit;
    }
    return Source{
            .bayer = *bayer,
            .data = frame.planes[0].data,
            .stride = stride,
            .width = static_cast<int>(width),
            .height = static_cast<int>(height),
            .black = std::clamp(black, 0.0, white - 1.0),
            .white = white,
    };
}

bool SoftIsp::Process(const CaptureFormat& format, const CapturedFrame& frame,
                      const IspParams& params, I420Image* out, const IspOptions& options) {
    stats_ = {};
    const auto usable = MakeSource(format, frame, options.analogue_gain);
    if (!usable.has_value()) return false;
    const Source& source = *usable;
    const int w = source.width;
    const int h = source.height;
    // Binned output also has to have an even size.
    const bool half = options.half && w >= 4 && h >= 4;
    const bool still = !half && options.still_gain > 0.0;
    if (still) still_samples_ = SampleLight(source);
    region_ = {0, 0, w, h};
    if (options.region.width > 0 && options.region.height > 0) {
        // Multiples of 4 start a group of any packing.
        const int left = std::clamp(options.region.x, 0, w - 1) & ~3;
        const int top = std::clamp(options.region.y, 0, h - 1) & ~3;
        const int right =
                std::clamp((options.region.x + options.region.width + 3) & ~3, left + 2, w);
        const int bottom =
                std::clamp((options.region.y + options.region.height + 3) & ~3, top + 2, h);
        region_ = {left, top, right - left, bottom - top};
    }
    double scale = options.scale;
    if (!half && uses_gpu() && scale < 1.0 && scale >= kMinCutScale) {
        const Rect all = region_;
        region_.width = static_cast<int32_t>(std::lround(all.width * scale / 2.0)) * 2;
        region_.height = static_cast<int32_t>(std::lround(all.height * scale / 2.0)) * 2;
        region_.x = all.x + (((all.width - region_.width) / 2) & ~3);
        region_.y = all.y + (((all.height - region_.height) / 2) & ~3);
        scale = 1.0;
    }
    if (half) {
        region_.width = std::max(region_.width & ~3, 4);
        region_.height = std::max(region_.height & ~3, 4);
        region_.x = std::min(region_.x, (w - region_.width) & ~3);
        region_.y = std::min(region_.y, (h - region_.height) & ~3);
    }

    if (pool_ == nullptr) pool_ = std::make_unique<WorkerPool>();
    // Its memory may be needed for the new image.
    out->Release();
    // The statistics are gathered meanwhile.
    Develop(params, options, w);
    const bool submitted = SubmitToGpu(source, frame.planes[0], params, options, half, scale);
    GatherStats(source, options);
    if (options.focus.width > 0 && options.focus.height > 0) {
        stats_.sharpness = MeasureSharpness(source, options.focus);
    }
    if (submitted) {
        if (gpu_->Finish(out)) {
            out->full_range = false;
            return true;
        }
        LOG(ERROR) << "GPU failed, using the CPU from now on";
        gpu_failed_ = true;
    }

    BuildLuts(source.bayer, source.black, params, still);
    const int binning = half ? 2 : 1;
    out->Resize(region_.width / binning, region_.height / binning);
    out->full_range = false;
    if (has_ccm_) {
        std::array<int32_t, 9> fixed;
        for (size_t i = 0; i < fixed.size(); ++i) {
            fixed[i] = static_cast<int32_t>(std::lround(rendering_.ccm[i] * 1024.0));
        }
        if (half) {
            ProcessHalf(source, linear_luts_, &fixed, out);
        } else {
            ProcessFull(source, linear_luts_, &fixed, still, out);
        }
    } else if (half) {
        ProcessHalf(source, luts_, nullptr, out);
    } else {
        ProcessFull(source, luts_, nullptr, still, out);
    }

    if (still) {
        const int noise =
                static_cast<int>(std::clamp(std::log2(options.still_gain) * 3.0, 0.0, 12.0));
        FilterPlane(out->y(), out->y_stride(), out->width(), out->height(), noise,
                    options.still_gain < 2.0);
        if (noise > 0) {
            for (auto* plane : {out->u(), out->v()}) {
                FilterPlane(plane, out->uv_stride(), out->width() / 2, out->height() / 2,
                            noise + 4, false);
            }
        }
        if (!has_ccm_) Saturate(out, 0, out->height() / 2);
    }
    return true;
}

bool SoftIsp::StartHdr() {
    return uses_gpu() && gpu_->StartHdr();
}

bool SoftIsp::StartHdr(const CaptureFormat& format, const CapturedFrame& frame,
                       const IspOptions& options, double ratio) {
    return ForHdr(format, frame, options,
                  [&](const GpuIsp::Job& job) { return gpu_->StartHdr(job, ratio); });
}

bool SoftIsp::MergeHdr(const CaptureFormat& format, const CapturedFrame& frame,
                       const IspOptions& options, double ratio) {
    return ForHdr(format, frame, options,
                  [&](const GpuIsp::Job& job) { return gpu_->MergeHdr(job, ratio); });
}

bool SoftIsp::ForHdr(const CaptureFormat& format, const CapturedFrame& frame,
                     const IspOptions& options,
                     const std::function<bool(const GpuIsp::Job&)>& function) {
    const auto source = MakeSource(format, frame, options.analogue_gain);
    if (!source.has_value() || !uses_gpu() || frame.planes[0].dmabuf < 0) return false;
    static const Tuning kNeutral;
    const Tuning& tuning = tuning_ != nullptr ? *tuning_ : kNeutral;
    const Rendering noise =
            tuning.Render(1.0, 1.0, options.analogue_gain, options.gain, source->width);
    GpuIsp::Job job;
    job.bayer = source->bayer;
    job.dmabuf = frame.planes[0].dmabuf;
    job.dmabuf_size = frame.planes[0].dmabuf_size;
    job.offset = static_cast<uint32_t>(frame.planes[0].dmabuf_offset);
    job.stride = source->stride;
    job.frame = {source->width, source->height};
    job.black = source->black;
    job.white = source->white;
    job.rendering = &noise;
    return function(job);
}

double SoftIsp::MeasureLight(const CaptureFormat& format, const CapturedFrame& frame,
                             const IspOptions& options) const {
    const auto source = MakeSource(format, frame, options.analogue_gain);
    if (!source.has_value()) return 0.0;
    const std::vector<float> samples = SampleLight(*source);
    if (samples.size() != still_samples_.size()) return 0.0;
    double now = 0.0, then = 0.0;
    int count = 0;
    for (size_t i = 0; i < samples.size(); ++i) {
        const float a = samples[i], b = still_samples_[i];
        if (a > kMostLight || b > kMostLight || a + b < kLeastLight) continue;
        now += a;
        then += b;
        ++count;
    }
    return count >= kLeastSamples && then > 0.0 ? std::max(now / then, 0.0) : 0.0;
}

std::vector<float> SoftIsp::SampleLight(const Source& source) {
    // Green is what most light is in.
    int green = 0;
    while (source.bayer.pattern[green] == BayerColor::kRed ||
           source.bayer.pattern[green] == BayerColor::kBlue) {
        ++green;
    }
    std::vector<float> samples;
    samples.reserve(ChunkCount(source.height, kLightStep) *
                    static_cast<size_t>(ChunkCount(source.width, kLightStep)));
    const double scale = 1.0 / (source.white - source.black);
    for (int y = green / 2; y < source.height; y += kLightStep) {
        const uint8_t* const row = source.data + static_cast<size_t>(y) * source.stride;
        for (int x = green % 2; x < source.width; x += kLightStep) {
            samples.push_back(static_cast<float>(
                    (SampleAt(source.bayer, row, x) - source.black) * scale));
        }
    }
    return samples;
}

double SoftIsp::MeasureBrightest(const CaptureFormat& format, const CapturedFrame& frame,
                                 const IspOptions& options) const {
    const auto source = MakeSource(format, frame, options.analogue_gain);
    if (!source.has_value()) return 1.0;
    std::vector<int> values;
    values.reserve(ChunkCount(source->height, kBrightestStep) *
                   static_cast<size_t>(ChunkCount(source->width, kBrightestStep)));
    for (int y = 0; y + 1 < source->height; y += kBrightestStep) {
        const uint8_t* const top = source->data + static_cast<size_t>(y) * source->stride;
        const uint8_t* const bottom = top + source->stride;
        for (int x = 0; x + 1 < source->width; x += kBrightestStep) {
            values.push_back(std::max(
                    {SampleAt(source->bayer, top, x), SampleAt(source->bayer, top, x + 1),
                     SampleAt(source->bayer, bottom, x), SampleAt(source->bayer, bottom, x + 1)}));
        }
    }
    if (values.empty()) return 1.0;
    const auto nth = values.end() - 1 -
                     static_cast<ptrdiff_t>(static_cast<double>(values.size()) * kBrightestShare);
    std::nth_element(values.begin(), nth, values.end());
    return std::max(*nth - source->black, 0.0) / (source->white - source->black);
}

bool SoftIsp::FinishHdr(double exposure, I420Image* out) {
    HdrLight light;
    return uses_gpu() && gpu_->MeasureHdr(&light) &&
           gpu_->FinishHdr(MakeHdrLook(light, exposure), out);
}

double SoftIsp::MeasureSharpness(const Source& source, const Rect& region) {
    // The slopes of the two greens of a block show the same details, but their
    // noise has nothing in common: on average, their product is free of it.
    const BayerFormat& bayer = source.bayer;
    int greens[2] = {};
    int found = 0;
    for (int i = 0; i < 4 && found < 2; ++i) {
        if (bayer.pattern[i] == BayerColor::kGreenRed ||
            bayer.pattern[i] == BayerColor::kGreenBlue) {
            greens[found++] = i;
        }
    }
    // Neighbouring blocks of large frames differ little even when in focus.
    const int reach = source.width > kMaxFineStatsWidth ? 2 : 1;
    // Multiples of 4 start a group of any packing.
    const int left = std::clamp(region.x, 0, source.width) & ~3;
    const int right = std::clamp(region.x + region.width, 0, source.width) & ~3;
    const int top = std::clamp(region.y, 0, source.height) & ~1;
    const int bottom = std::clamp(region.y + region.height, 0, source.height) & ~1;
    const int blocks = (right - left) / 2;
    const int step = std::max((bottom - top) / kMaxSharpnessRows, 1) * 2;
    const int rows = (bottom - top - 2 * reach) / step;
    if (found < 2 || blocks <= 2 * reach || rows <= 0) return 0.0;

    struct Sums {
        double level = 0.0;
        double product = 0.0;
        double square = 0.0;
    };
    constexpr int kChunkRows = 8;
    std::vector<Sums> partial(ChunkCount(rows, kChunkRows));
    pool_->Run(static_cast<int>(partial.size()), [&](int chunk) {
        thread_local std::vector<uint16_t> unpacked;
        const size_t width = static_cast<size_t>(blocks) * 2;
        unpacked.resize(4 * width);
        // Both greens, here and below.
        const uint16_t* green[4];
        for (int i = 0; i < 4; ++i) green[i] = unpacked.data() + width * i + greens[i % 2] % 2;
        Sums sums;
        const int end = std::min((chunk + 1) * kChunkRows, rows);
        for (int row = chunk * kChunkRows; row < end; ++row) {
            for (int i = 0; i < 4; ++i) {
                const int y = top + row * step + greens[i % 2] / 2 + (i / 2) * 2 * reach;
                UnpackBayerRow(
                        bayer,
                        source.data + static_cast<size_t>(y) * source.stride + bayer.RowBytes(left),
                        width, unpacked.data() + width * i);
            }
            int64_t level = 0, product = 0, square = 0;
            for (int x = 0; x < 2 * (blocks - reach); x += 2) {
                const int first = green[0][x], second = green[1][x];
                const int across =
                        (green[0][x + 2 * reach] - first) * (green[1][x + 2 * reach] - second);
                const int down = (green[2][x] - first) * (green[3][x] - second);
                level += first + second;
                product += across + down;
                square += static_cast<int64_t>(across) * across + static_cast<int64_t>(down) * down;
            }
            sums.level += static_cast<double>(level);
            sums.product += static_cast<double>(product);
            sums.square += static_cast<double>(square);
        }
        partial[chunk] = sums;
    });
    Sums total;
    for (const Sums& sums : partial) {
        total.level += sums.level;
        total.product += sums.product;
        total.square += sums.square;
    }
    const double count = static_cast<double>(rows) * (blocks - reach) * 2.0;
    const double level = std::max(total.level / count - source.black, 1.0);
    // What is left of the noise must not look like a peak where there is
    // nothing to see.
    const double floor = 16.0 * std::sqrt(total.square) / count;
    return (std::max(total.product / count, 0.0) + floor) / (level * level);
}

bool SoftIsp::SubmitToGpu(const Source& source, const CapturedFrame::Plane& plane,
                          const IspParams& params, const IspOptions& options, bool half,
                          double scale) {
    if (!uses_gpu() || plane.dmabuf < 0 || !GpuIsp::Supports(source.bayer)) return false;
    const auto scaled = [&](int32_t size) {
        return std::max(static_cast<int32_t>(std::lround(size * scale / 2.0)) * 2, 2);
    };
    const GpuIsp::Job job = {
            .bayer = source.bayer,
            .dmabuf = plane.dmabuf,
            .dmabuf_size = plane.dmabuf_size,
            .offset = static_cast<uint32_t>(plane.dmabuf_offset),
            .stride = source.stride,
            .frame = {source.width, source.height},
            .region = region_,
            .half = half,
            .output = {scaled(region_.width), scaled(region_.height)},
            .black = source.black,
            .white = source.white,
            .gains = {params.red_gain * params.digital_gain, params.digital_gain,
                      params.blue_gain * params.digital_gain},
            .veil = params.black,
            .sensitivity = options.sensitivity,
            // Sharpening noise makes it worse.
            .detail = std::clamp(1.0 - std::log2(std::max(options.gain, 1.0)) / 5.0, 0.0, 1.0),
            .saturation = has_ccm_ ? 1.0 : kSaturation,
            .budget_ms = options.frame_time_ms * kGpuShare,
            .rendering = &rendering_,
    };
    if (gpu_->Submit(job)) return true;
    LOG(ERROR) << "GPU failed, using the CPU from now on";
    gpu_failed_ = true;
    return false;
}

void SoftIsp::GatherStats(const Source& source, const IspOptions& options) {
    struct Sums {
        double colors[4] = {};
        double awb[4] = {};
        uint64_t clipped = 0;
        uint64_t blocks = 0;
        uint64_t awb_blocks = 0;
        uint64_t visible_blocks = 0;
        uint64_t histogram[kHistogramBins] = {};
        double luminance = 0.0;
        double weighted = 0.0;
        double weights = 0.0;
    };
    const BayerFormat& bayer = source.bayer;
    const double black = source.black;
    const int clipped = static_cast<int>(source.white * kClipped);
    const double range = source.white - black;
    const Rect& view = region_;
    const Rect& spot = options.metering;
    const bool whole = view.width == source.width && view.height == source.height;
    const bool has_spot = spot.width > 0 && spot.height > 0;
    const int step = 2 * (source.width > kMaxFineStatsWidth ? 8 : 4);
    // Rows of blocks per chunk.
    constexpr int kChunkBlocks = 8;
    const int block_rows = ChunkCount(source.height, step);
    const int chunks = ChunkCount(block_rows, kChunkBlocks);
    std::vector<Sums> partial(chunks);
    // Whole ones only.
    static_assert(kChunkBlocks % kZoneBlocks == 0);
    struct Zone {
        // Red, green, blue; and green again, of only one of the two samples.
        double colors[4] = {};
        int clipped = 0;
    };
    const int zone_columns = source.width / step / kZoneBlocks;
    const int zone_rows = source.height / step / kZoneBlocks;
    std::vector<Zone> zones(static_cast<size_t>(zone_columns) * zone_rows);
    stats_.rows.assign(block_rows, 0.0f);

    pool_->Run(chunks, [&](int chunk) {
        Sums sums;
        const int end = std::min((chunk + 1) * kChunkBlocks, block_rows);
        for (int block_row = chunk * kChunkBlocks; block_row < end; ++block_row) {
            const int y = block_row * step;
            const uint8_t* top = source.data + static_cast<size_t>(y) * source.stride;
            const uint8_t* bottom = top + source.stride;
            const double cy = std::abs(y + 1 - view.y - view.height / 2.0) / (view.height / 2.0);
            const int zone_row = block_row / kZoneBlocks;
            double green = 0.0;
            for (int x = 0; x < source.width; x += step) {
                const int values[4] = {SampleAt(bayer, top, x), SampleAt(bayer, top, x + 1),
                                       SampleAt(bayer, bottom, x), SampleAt(bayer, bottom, x + 1)};
                double block = 0.0;
                bool awb = true;
                const int zone_column = x / step / kZoneBlocks;
                Zone* const zone =
                        zone_column < zone_columns && zone_row < zone_rows
                                ? &zones[static_cast<size_t>(zone_row) * zone_columns + zone_column]
                                : nullptr;
                for (int i = 0; i < 4; ++i) {
                    const double value = std::max(values[i] - black, 0.0);
                    sums.colors[static_cast<int>(bayer.pattern[i])] += value;
                    sums.clipped += values[i] >= clipped;
                    const double linear = value / range;
                    block += linear / 4.0;
                    awb = awb && linear >= kAwbMin && linear <= kAwbMax;
                    // Red, green, blue. The noise has to cancel itself out, so
                    // what is below the black level counts as well.
                    const int channel = (static_cast<int>(bayer.pattern[i]) + 1) / 2;
                    if (channel == 1) green += value;
                    if (zone != nullptr) {
                        zone->colors[channel] += values[i] - black;
                        if (bayer.pattern[i] == BayerColor::kGreenRed) {
                            zone->colors[3] += values[i] - black;
                        }
                        zone->clipped += values[i] >= clipped;
                    }
                }
                ++sums.blocks;
                sums.luminance += block;
                if (awb) {
                    ++sums.awb_blocks;
                    for (int i = 0; i < 4; ++i) {
                        sums.awb[static_cast<int>(bayer.pattern[i])] +=
                                std::max(values[i] - black, 0.0);
                    }
                }

                const double cx = std::abs(x + 1 - view.x - view.width / 2.0) / (view.width / 2.0);
                const bool visible = cx <= 1.0 && cy <= 1.0;
                double weight = 0.0;
                if (has_spot) {
                    if (x + 1 >= spot.x && x + 1 < spot.x + spot.width && y + 1 >= spot.y &&
                        y + 1 < spot.y + spot.height) {
                        weight = 1.0;
                    }
                } else if (visible) {
                    weight = 1.0 + 2.0 * (1.0 - cx * cx) * (1.0 - cy * cy);
                }
                sums.weighted += weight * block;
                sums.weights += weight;
                if (visible) {
                    ++sums.visible_blocks;
                    ++sums.histogram[std::min(static_cast<int>(block * kHistogramBins),
                                              kHistogramBins - 1)];
                }
            }
            stats_.rows[block_row] =
                    static_cast<float>(green / range / (2.0 * ChunkCount(source.width, step)));
        }
        partial[chunk] = sums;
    });

    Sums total;
    for (const Sums& sums : partial) {
        for (int i = 0; i < 4; ++i) {
            total.colors[i] += sums.colors[i];
            total.awb[i] += sums.awb[i];
        }
        for (int i = 0; i < kHistogramBins; ++i) total.histogram[i] += sums.histogram[i];
        total.clipped += sums.clipped;
        total.blocks += sums.blocks;
        total.awb_blocks += sums.awb_blocks;
        total.visible_blocks += sums.visible_blocks;
        total.luminance += sums.luminance;
        total.weighted += sums.weighted;
        total.weights += sums.weights;
    }
    if (total.blocks == 0) return;
    MeasureZones(source, zone_columns, zone_rows, [&](int i) {
        return zones[i].clipped <= kMaxZoneClipped ? zones[i].colors : nullptr;
    });

    const auto mean = [&](const double* colors, uint64_t blocks, double* red, double* green,
                          double* blue) {
        // Each block has one red, one blue and two green samples.
        *red = colors[static_cast<int>(BayerColor::kRed)] / blocks / range;
        *blue = colors[static_cast<int>(BayerColor::kBlue)] / blocks / range;
        *green = (colors[static_cast<int>(BayerColor::kGreenRed)] +
                  colors[static_cast<int>(BayerColor::kGreenBlue)]) /
                 (2.0 * blocks) / range;
    };
    stats_.valid = true;
    mean(total.colors, total.blocks, &stats_.red, &stats_.green, &stats_.blue);
    stats_.saturated = static_cast<double>(total.clipped) / (4.0 * total.blocks);
    if (total.awb_blocks >= 16 && total.awb_blocks * 100 >= total.blocks) {
        mean(total.awb, total.awb_blocks, &stats_.awb_red, &stats_.awb_green, &stats_.awb_blue);
    }
    if (total.luminance > 0.0) {
        const double weight =
                total.weights > 0.0
                        ? (total.weighted / total.weights) / (total.luminance / total.blocks)
                        : 1.0;
        // A spot, or a part of the frame, may really differ a lot from the rest.
        stats_.metering_weight = has_spot || !whole
                                         ? (1.0 - kFrameWeight) * weight + kFrameWeight
                                         : std::clamp(weight, 0.6, 1.7);
        uint64_t above = 0;
        for (int bin = kHistogramBins - 1; bin >= 0; --bin) {
            above += total.histogram[bin];
            if (above > 0 && above * 100 >= total.visible_blocks * 3) {
                stats_.highlight = (bin + 1.0) / kHistogramBins;
                break;
            }
        }
    }
}

void SoftIsp::MeasureZones(const Source& source, int columns, int rows,
                           const std::function<const double*(int)>& zone) {
    const double range = source.white - source.black;
    const double unit = std::exp2(source.bayer.bits - 10);
    // To the mean of a colour with one sample per block, 0-1.
    const double scale = 1.0 / (kZoneBlocks * kZoneBlocks * range);
    // Red, green, blue, and what to find the darkest ones by.
    std::vector<std::array<float, 4>> all;
    all.reserve(static_cast<size_t>(columns) * rows);
    for (int row = 0; row < rows; ++row) {
        // As in the shaders: the table covers 4:3, of which modes show all of the
        // width.
        const double y = std::clamp(
                0.5 + ((row + 0.5) / rows - 0.5) * source.height / (0.75 * source.width), 0.0, 1.0);
        const double v = y * (Rendering::kLensHeight - 1);
        const int top = std::min(static_cast<int>(v), Rendering::kLensHeight - 2);
        for (int column = 0; column < columns; ++column) {
            const double* const colors = zone(row * columns + column);
            if (colors == nullptr) continue;
            const double u = (column + 0.5) / columns * (Rendering::kLensWidth - 1);
            const int left = std::min(static_cast<int>(u), Rendering::kLensWidth - 2);
            std::array<float, 3> mean;
            for (int i = 0; i < 3; ++i) {
                const auto at = [&](int dx, int dy) -> double {
                    return rendering_.lens[(top + dy) * Rendering::kLensWidth + left + dx][i];
                };
                const double a = at(0, 0) + (at(1, 0) - at(0, 0)) * (u - left);
                const double b = at(0, 1) + (at(1, 1) - at(0, 1)) * (u - left);
                // Two of the four samples of a block are green.
                mean[i] = static_cast<float>((a + (b - a) * (v - top)) * colors[i] * scale /
                                             (i == 1 ? 2.0 : 1.0));
            }
            const double green = colors[1] * scale / 2.0;
            // The darkest of many are those where the noise makes them so. Finding
            // them by one half of green, and measuring the other, is fair.
            const double first = colors[3] * scale;
            const double lens = green != 0.0 ? mean[1] / green : 1.0;
            all.push_back({mean[0], static_cast<float>((2.0 * green - first) * lens), mean[2],
                           static_cast<float>(first * lens)});
            const double level = std::max(green, 0.0) * range / unit;
            const double noise = std::sqrt((rendering_.noise_shot * level + rendering_.noise_read) /
                                           (2.0 * kZoneBlocks * kZoneBlocks)) *
                                 unit / range;
            if (green > std::max(kZoneMin, kZoneMinNoise * noise)) stats_.zones.push_back(mean);
        }
    }
    stats_.zone_count = columns * rows;
    const size_t darkest = std::max<size_t>(
            static_cast<size_t>(static_cast<double>(columns) * rows * kDarkZones), 4);
    if (all.size() < 4 * darkest) return;
    std::nth_element(all.begin(), all.begin() + static_cast<ptrdiff_t>(darkest), all.end(),
                     [](const auto& a, const auto& b) { return a[3] < b[3]; });
    for (size_t i = 0; i < darkest; ++i) {
        for (int k = 0; k < 3; ++k) stats_.dark[k] += all[i][k] / static_cast<double>(darkest);
    }
}

template <typename T>
void SoftIsp::ProcessFull(const Source& source, const std::array<std::vector<T>, 4>& luts,
                          const std::array<int32_t, 9>* ccm, bool still, I420Image* out) {
    const BayerFormat& bayer = source.bayer;
    const int width = region_.width;
    // Unpack a few samples more than needed on both sides, where there are any.
    const int left = std::max(region_.x - kPadding, 0);
    const int right = std::min(region_.x + width + kPadding, source.width);

    pool_->Run(ChunkCount(region_.height, kChunkRows), [&](int chunk) {
        thread_local std::vector<uint16_t> unpacked;
        thread_local std::vector<T> mosaic;
        thread_local std::vector<uint8_t> argb;
        const uint8_t* gamma = gamma_.data();
        const int first = chunk * kChunkRows;
        const int rows = std::min(kChunkRows, region_.height - first);
        const size_t mosaic_stride = static_cast<size_t>(width) + 2 * kPadding;
        unpacked.resize(right - left);
        mosaic.resize(mosaic_stride * (rows + 2));
        argb.resize(static_cast<size_t>(width) * 4 * rows);

        for (int i = 0; i < rows + 2; ++i) {
            // Mirrored at the edges of the frame, which keeps the colours.
            const int y = Reflect(region_.y + first + i - 1, source.height);
            UnpackBayerRow(bayer,
                           source.data + static_cast<size_t>(y) * source.stride +
                                   bayer.RowBytes(left),
                           right - left, unpacked.data());
            const T* even = luts[static_cast<int>(bayer.ColorAt(0, y))].data();
            const T* odd = luts[static_cast<int>(bayer.ColorAt(1, y))].data();
            // `dst[x]` is column x of the region.
            T* dst = mosaic.data() + mosaic_stride * i + kPadding;
            T* row = dst + (left - region_.x);
            for (int x = 0; x < right - left; x += 2) {
                row[x] = even[unpacked[x]];
                row[x + 1] = odd[unpacked[x + 1]];
            }
            if (left == region_.x) dst[-1] = dst[1];
            if (right == region_.x + width) dst[width] = dst[width - 2];
        }
        for (int i = 0; i < rows; ++i) {
            const T* mid = mosaic.data() + mosaic_stride * (i + 1) + kPadding;
            const T* up = mid - mosaic_stride;
            const T* down = mid + mosaic_stride;
            const int y = region_.y + first + i;
            uint8_t* dst = argb.data() + static_cast<size_t>(width) * 4 * i;
            if (still) {
                ccm ? DemosaicRow<true, true>(up, mid, down, width, bayer, y, ccm, gamma, dst)
                    : DemosaicRow<true, false>(up, mid, down, width, bayer, y, ccm, gamma, dst);
            } else {
                ccm ? DemosaicRow<false, true>(up, mid, down, width, bayer, y, ccm, gamma, dst)
                    : DemosaicRow<false, false>(up, mid, down, width, bayer, y, ccm, gamma, dst);
            }
        }
        StoreRows(argb.data(), width, first, rows, out);
        // Stills are saturated after they are filtered.
        if (ccm == nullptr && !still) Saturate(out, first / 2, rows / 2);
    });
}

template <typename T>
void SoftIsp::ProcessHalf(const Source& source, const std::array<std::vector<T>, 4>& luts,
                          const std::array<int32_t, 9>* ccm, I420Image* out) {
    const BayerFormat& bayer = source.bayer;
    const int width = region_.width;
    int red = 0;
    int blue = 0;
    int greens[2] = {};
    int found = 0;
    for (int i = 0; i < 4; ++i) {
        if (bayer.pattern[i] == BayerColor::kRed) {
            red = i;
        } else if (bayer.pattern[i] == BayerColor::kBlue) {
            blue = i;
        } else {
            greens[found++] = i;
        }
    }

    pool_->Run(ChunkCount(out->height(), kChunkRows), [&](int chunk) {
        thread_local std::vector<uint16_t> unpacked;
        thread_local std::vector<uint8_t> argb;
        const uint8_t* gamma = gamma_.data();
        const int first = chunk * kChunkRows;
        const int rows = std::min(kChunkRows, out->height() - first);
        const int out_width = width / 2;
        unpacked.resize(2 * static_cast<size_t>(width));
        argb.resize(static_cast<size_t>(out_width) * 4 * rows);
        const uint16_t* row[2] = {unpacked.data(), unpacked.data() + width};
        const T* lut[4];
        for (int i = 0; i < 4; ++i) lut[i] = luts[static_cast<int>(bayer.pattern[i])].data();
        const uint16_t* const r = row[red / 2] + red % 2;
        const uint16_t* const g0 = row[greens[0] / 2] + greens[0] % 2;
        const uint16_t* const g1 = row[greens[1] / 2] + greens[1] % 2;
        const uint16_t* const b = row[blue / 2] + blue % 2;

        for (int i = 0; i < rows; ++i) {
            const int y = region_.y + 2 * (first + i);
            for (int line = 0; line < 2; ++line) {
                UnpackBayerRow(bayer,
                               source.data + static_cast<size_t>(y + line) * source.stride +
                                       bayer.RowBytes(region_.x),
                               width, unpacked.data() + static_cast<size_t>(line) * width);
            }
            uint8_t* dst = argb.data() + static_cast<size_t>(out_width) * 4 * i;
            for (int x = 0; x < out_width; ++x) {
                const int green =
                        (lut[greens[0]][g0[2 * x]] + lut[greens[1]][g1[2 * x]] + 1) >> 1;
                WritePixel(lut[red][r[2 * x]], green, lut[blue][b[2 * x]], ccm, gamma,
                           dst + 4 * x);
            }
        }
        StoreRows(argb.data(), out_width, first, rows, out);
        if (ccm == nullptr) Saturate(out, first / 2, rows / 2);
    });
}

// Smooths noise and sharpens detail in place, from the unfiltered neighbours of
// each pixel, so that the result does not depend on the order.
void SoftIsp::FilterPlane(uint8_t* pixels, int stride, int width, int height, int noise,
                          bool sharpen) {
    if (width < 3 || height < 3) return;
    constexpr int kRows = 64;
    // Rows 1 to height - 2 are filtered.
    const int chunks = ChunkCount(height - 2, kRows);
    // The unfiltered rows around each chunk, which its neighbours change.
    std::vector<uint8_t> above(static_cast<size_t>(chunks) * width);
    std::vector<uint8_t> below(static_cast<size_t>(chunks) * width);
    for (int chunk = 0; chunk < chunks; ++chunk) {
        const int begin = 1 + chunk * kRows;
        const int end = std::min(begin + kRows, height - 1);
        std::copy_n(pixels + static_cast<size_t>(begin - 1) * stride, width,
                    above.data() + static_cast<size_t>(chunk) * width);
        std::copy_n(pixels + static_cast<size_t>(end) * stride, width,
                    below.data() + static_cast<size_t>(chunk) * width);
    }
    pool_->Run(chunks, [&](int chunk) {
        const int begin = 1 + chunk * kRows;
        const int end = std::min(begin + kRows, height - 1);
        uint8_t* previous = above.data() + static_cast<size_t>(chunk) * width;
        for (int y = begin; y < end; ++y) {
            uint8_t* row = pixels + static_cast<size_t>(y) * stride;
            const uint8_t* next = y + 1 < end ? row + stride
                                              : below.data() + static_cast<size_t>(chunk) * width;
            int left = row[0];
            for (int x = 1; x < width - 1; ++x) {
                const int center = row[x];
                const int right = row[x + 1];
                const int up = previous[x];
                const int down = next[x];
                previous[x] = static_cast<uint8_t>(center);
                const int average = (up + down + left + right + 2) / 4;
                const int detail = center - average;
                const int low = std::min({left, right, up, down});
                const int high = std::max({left, right, up, down});
                if (noise && high - low <= 2 * noise && std::abs(detail) <= noise) {
                    row[x] = static_cast<uint8_t>((center + average + 1) / 2);
                } else if (sharpen && std::abs(detail) >= 4 && center > low && center < high) {
                    row[x] = static_cast<uint8_t>(
                            std::clamp(center + std::clamp(detail / 4, -4, 4), low, high));
                }
                left = center;
            }
        }
    });
}

void DemosaicBilinear(const uint8_t* mosaic, int width, int height, const BayerFormat& format,
                      uint8_t* argb) {
    std::vector<uint8_t> rows[3];
    for (auto& row : rows) row.resize(static_cast<size_t>(width) + 2);
    for (int y = 0; y < height; ++y) {
        for (int i = 0; i < 3; ++i) {
            const uint8_t* src =
                    mosaic + static_cast<size_t>(Reflect(y + i - 1, height)) * width;
            std::copy_n(src, width, rows[i].data() + 1);
            rows[i][0] = src[1];
            rows[i][width + 1] = src[width - 2];
        }
        DemosaicRow<false, false>(rows[0].data() + 1, rows[1].data() + 1, rows[2].data() + 1, width,
                                  format, y, nullptr, nullptr,
                                  argb + static_cast<size_t>(y) * width * 4);
    }
}

}  // namespace aidl::android::hardware::camera::mainline
