/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "v4l2/VideoDevice.h"

namespace aidl::android::hardware::camera::mainline {

struct Size {
    int32_t width = 0;
    int32_t height = 0;

    int64_t Area() const { return static_cast<int64_t>(width) * height; }
    // Whether an image of `other` can be cut out of this one.
    bool Contains(const Size& other) const {
        return width >= other.width && height >= other.height;
    }
    bool operator==(const Size& other) const {
        return width == other.width && height == other.height;
    }
    bool operator!=(const Size& other) const { return !(*this == other); }
};

// A way to run the capture device: pixel format, frame size and the frame
// intervals it supports there.
struct CaptureMode {
    uint32_t fourcc = 0;
    Size size;
    bool emulated = false;
    // Shortest first.
    std::vector<Fraction> intervals;

    int64_t MinFrameDurationNs() const;
};

// An output size the camera offers to Android, and the shortest frame
// duration at which it can be produced.
struct OutputSize {
    Size size;
    int64_t min_frame_duration_ns = 0;
    // Larger than every capture size: for video only, a photo would pretend to
    // have details that it has not.
    bool enlarged = false;
};

// Decides which output sizes a camera offers, and which capture mode feeds a
// given set of output streams.
//
// Every output is produced from a single capture stream by center cropping
// to the output's aspect ratio and scaling down, so an output can be served
// by any capture size that contains it.
class StreamPlanner {
  public:
    static constexpr int32_t kDefaultFrameRate = 30;
    // How much larger than the capture size an output may be: for the sake of a
    // higher frame rate, e.g. 3840x2160 at 60 fps from 3264x1836, or for a
    // standard size that the sensor has no mode for.
    static constexpr double kMaxEnlargement = 1.25;

    // `gpu`: raw frames are processed on the GPU, which is fast enough for
    // large outputs at more than 30 fps, and can enlarge.
    explicit StreamPlanner(const std::vector<FormatDescription>& formats, bool gpu = false);

    // Largest first.
    const std::vector<OutputSize>& OutputSizes() const { return output_sizes_; }
    bool IsOutputSize(const Size& size) const;
    // Whether `size` is offered, but not for photos.
    bool IsEnlarged(const Size& size) const;
    // The capture size with the full field of view. That is the largest one,
    // but the raw modes of a sensor all span its width, so there the tallest
    // shape comes first: 3264x2448 shows more than 3840x2160.
    Size MaxSize() const { return max_size_; }
    // Frame rates (frames per second) that some capture mode supports,
    // ascending.
    std::vector<int32_t> FrameRates() const;

    // Picks the capture mode for a set of outputs, or nullopt when there is
    // none that contains all of them.
    //
    // Preferred are, in order: `fps` or more (up to `fps`, a higher frame rate
    // wins), a size that contains the outputs over one to enlarge, the smallest
    // size, an uncompressed format, a format not emulated by the driver.
    std::optional<CaptureMode> Plan(const std::vector<Size>& outputs,
                                    int32_t fps = kDefaultFrameRate) const;
    // As Plan(), but the capture mode must be the raw Bayer mode of
    // `raw_size` exactly, so a RAW output gets unscaled sensor samples.
    std::optional<CaptureMode> PlanRaw(const std::vector<Size>& outputs, Size raw_size) const;
    // The raw Bayer capture mode with the full field of view, if the sensor
    // delivers one.
    std::optional<CaptureMode> RawMode() const;

    const std::vector<CaptureMode>& Modes() const { return modes_; }

  private:
    // Whether `mode` can feed outputs up to `size` by enlarging a little.
    bool Enlarges(const CaptureMode& mode, const Size& size) const;

    const bool gpu_;
    std::vector<CaptureMode> modes_;
    std::vector<OutputSize> output_sizes_;
    Size max_size_;
};

}  // namespace aidl::android::hardware::camera::mainline
