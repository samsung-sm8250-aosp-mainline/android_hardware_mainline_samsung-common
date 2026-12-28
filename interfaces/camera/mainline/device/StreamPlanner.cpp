/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "device/StreamPlanner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <tuple>

#include "isp/BayerFormat.h"
#include "v4l2/PixelFormats.h"

namespace aidl::android::hardware::camera::mainline {

namespace {

// Sizes offered in addition to the capture sizes when they fit into the
// largest one: the sizes apps and CTS commonly ask for.
constexpr Size kStandardSizes[] = {
        {3840, 2160}, {1920, 1080}, {1440, 1080}, {1280, 720}, {640, 480}, {320, 240}, {176, 144},
};

// Advertised frame rate caps. The software ISP is not fast enough for large
// sizes at more than 30 fps, or anything above 60, unless it runs on the GPU.
constexpr int32_t kMaxFrameRate = 60;
constexpr int32_t kMaxFrameRateGpu = 120;
constexpr int64_t kMinLargeFrameDurationNs = 1'000'000'000LL / 30;
constexpr int64_t kLargeArea = 1920LL * 1080;
constexpr int64_t kLargeAreaGpu = 3840LL * 2160;

int32_t MaxFrameRate(bool gpu) {
    return gpu ? kMaxFrameRateGpu : kMaxFrameRate;
}

// Frame rates are rounded to whole numbers; allow a little slack for
// intervals like 1001/30000.
int32_t FrameRate(int64_t frame_duration_ns) {
    if (frame_duration_ns <= 0) return 0;
    return static_cast<int32_t>(std::lround(1e9 / static_cast<double>(frame_duration_ns)));
}

// Whether `size` has a wider field of view than `best`, see MaxSize().
bool WiderView(const Size& size, const Size& best, bool sensor) {
    if (sensor && best.Area() > 0) {
        const double shape = static_cast<double>(size.height) / size.width;
        const double best_shape = static_cast<double>(best.height) / best.width;
        // Modes of one shape may differ by a few pixels.
        if (std::abs(shape - best_shape) > 0.02) return shape > best_shape;
    }
    return size.Area() > best.Area();
}

}  // namespace

int64_t CaptureMode::MinFrameDurationNs() const {
    return intervals.empty() ? 0 : intervals.front().ToNanoseconds();
}

StreamPlanner::StreamPlanner(const std::vector<FormatDescription>& formats, bool gpu)
    : gpu_(gpu) {
    for (const auto& format : formats) {
        // Processed formats, and raw ones through the software ISP.
        if (!IsProcessedPixelFormat(format.fourcc) && !IsIspPixelFormat(format.fourcc)) continue;
        for (const auto& frame_size : format.sizes) {
            if (frame_size.width == 0 || frame_size.height == 0) continue;
            if (frame_size.intervals.empty()) continue;
            CaptureMode mode;
            mode.fourcc = format.fourcc;
            mode.size = {static_cast<int32_t>(frame_size.width),
                         static_cast<int32_t>(frame_size.height)};
            mode.emulated = format.emulated;
            mode.intervals = frame_size.intervals;
            modes_.push_back(std::move(mode));
        }
    }

    const bool sensor = !modes_.empty() &&
                        std::all_of(modes_.begin(), modes_.end(), [](const CaptureMode& mode) {
                            return IsIspPixelFormat(mode.fourcc);
                        });
    for (const auto& mode : modes_) {
        if (WiderView(mode.size, max_size_, sensor)) max_size_ = mode.size;
    }

    Size largest;
    for (const auto& mode : modes_) {
        if (mode.size.Area() > largest.Area()) largest = mode.size;
    }

    // Capture sizes plus the standard ones that fit, each with the shortest
    // frame duration of the modes that contain it.
    std::vector<Size> sizes;
    for (const auto& mode : modes_) sizes.push_back(mode.size);
    for (const auto& standard : kStandardSizes) {
        if (largest.Contains(standard) ||
            std::any_of(modes_.begin(), modes_.end(),
                        [&](const CaptureMode& mode) { return Enlarges(mode, standard); })) {
            sizes.push_back(standard);
        }
    }
    for (const auto& size : sizes) {
        if (IsOutputSize(size)) continue;
        int64_t best = std::numeric_limits<int64_t>::max();
        for (const auto& mode : modes_) {
            if (mode.size.Contains(size) || Enlarges(mode, size)) {
                best = std::min(best, mode.MinFrameDurationNs());
            }
        }
        if (best == std::numeric_limits<int64_t>::max() || best <= 0) continue;
        const int64_t floor = size.Area() > (gpu_ ? kLargeAreaGpu : kLargeArea)
                                      ? kMinLargeFrameDurationNs
                                      : 1'000'000'000LL / MaxFrameRate(gpu_);
        const bool contained =
                std::any_of(modes_.begin(), modes_.end(),
                            [&](const CaptureMode& mode) { return mode.size.Contains(size); });
        output_sizes_.push_back({size, std::max(best, floor), !contained});
    }
    std::sort(output_sizes_.begin(), output_sizes_.end(),
              [](const OutputSize& a, const OutputSize& b) {
                  return std::make_tuple(a.size.Area(), a.size.width) >
                         std::make_tuple(b.size.Area(), b.size.width);
              });
}

bool StreamPlanner::IsOutputSize(const Size& size) const {
    return std::any_of(output_sizes_.begin(), output_sizes_.end(),
                       [&](const OutputSize& output) { return output.size == size; });
}

bool StreamPlanner::IsEnlarged(const Size& size) const {
    return std::any_of(output_sizes_.begin(), output_sizes_.end(), [&](const OutputSize& output) {
        return output.size == size && output.enlarged;
    });
}

std::vector<int32_t> StreamPlanner::FrameRates() const {
    std::set<int32_t> rates;
    for (const auto& mode : modes_) {
        for (const auto& interval : mode.intervals) {
            const int32_t rate = FrameRate(interval.ToNanoseconds());
            if (rate > 0 && rate <= MaxFrameRate(gpu_)) rates.insert(rate);
        }
    }
    return std::vector<int32_t>(rates.begin(), rates.end());
}

std::optional<CaptureMode> StreamPlanner::RawMode() const {
    const CaptureMode* best = nullptr;
    for (const auto& mode : modes_) {
        if (!IsIspPixelFormat(mode.fourcc)) continue;
        if (best == nullptr || WiderView(mode.size, best->size, /*sensor=*/true)) best = &mode;
    }
    if (best == nullptr) return std::nullopt;
    return *best;
}

std::optional<CaptureMode> StreamPlanner::PlanRaw(const std::vector<Size>& outputs,
                                                  Size raw_size) const {
    for (const auto& mode : modes_) {
        if (mode.size != raw_size || !IsIspPixelFormat(mode.fourcc)) continue;
        const bool fits = std::all_of(outputs.begin(), outputs.end(), [&](const Size& output) {
            return mode.size.Contains(output);
        });
        if (fits) return mode;
    }
    return std::nullopt;
}

bool StreamPlanner::Enlarges(const CaptureMode& mode, const Size& size) const {
    return gpu_ && IsIspPixelFormat(mode.fourcc) && !mode.size.Contains(size) &&
           mode.size.width * kMaxEnlargement >= size.width &&
           mode.size.height * kMaxEnlargement >= size.height;
}

std::optional<CaptureMode> StreamPlanner::Plan(const std::vector<Size>& outputs,
                                               int32_t fps) const {
    Size needed;
    for (const auto& output : outputs) {
        needed.width = std::max(needed.width, output.width);
        needed.height = std::max(needed.height, output.height);
    }

    // Lower is better.
    const int64_t preferred = 1'000'000'000LL / std::max(fps, kDefaultFrameRate);
    auto score = [&](const CaptureMode& mode) {
        // Rates like 59.9 fps are as good.
        const int64_t shortest = mode.MinFrameDurationNs();
        const int64_t duration = shortest <= preferred + preferred / 50 ? preferred : shortest;
        return std::make_tuple(duration, !mode.size.Contains(needed), mode.size.Area(),
                               IsIspPixelFormat(mode.fourcc), IsCompressedPixelFormat(mode.fourcc),
                               mode.emulated, mode.fourcc);
    };

    // Not to avoid a mode that is just slightly too slow.
    const bool enlarge = fps > kDefaultFrameRate ||
                         std::none_of(modes_.begin(), modes_.end(), [&](const CaptureMode& mode) {
                             return mode.size.Contains(needed);
                         });
    const CaptureMode* best = nullptr;
    for (const auto& mode : modes_) {
        if (!mode.size.Contains(needed) && !(enlarge && Enlarges(mode, needed))) continue;
        if (best == nullptr || score(mode) < score(*best)) best = &mode;
    }
    if (best == nullptr) return std::nullopt;
    return *best;
}

}  // namespace aidl::android::hardware::camera::mainline
