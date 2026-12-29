/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <vector>

#include "convert/Image.h"
#include "isp/BayerFormat.h"
#include "isp/GpuIsp.h"
#include "isp/Tuning.h"
#include "utils/WorkerPool.h"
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
    // Metered block luminance (see IspOptions) over the plain mean, for AE.
    double metering_weight = 1.0;
    // 97th percentile block luminance, for AE highlight protection.
    double highlight = 0.0;
    // Contrast of the details in IspOptions::focus, for AF; does not depend on
    // the brightness, nor much on noise.
    double sharpness = 0.0;
    // The following have the lens corrected. Red, green and blue of the darkest
    // parts of the image, 0 when not known.
    std::array<double, 3> dark = {};
    // Means of red, green and blue all over the image, without those that are
    // clipped or mostly noise, and how many there would be with them.
    std::vector<std::array<float, 3>> zones = {};
    int zone_count = 0;
    // Mean of green for rows all over the height; without lens correction.
    std::vector<float> rows = {};
};

// What 3A tells the ISP to apply.
struct IspParams {
    double red_gain = 1.0;
    double blue_gain = 1.0;
    double digital_gain = 1.0;
    // What to take from red, green and blue after these gains, so that black is
    // black: the lens scatters some light all over the image.
    std::array<double, 3> black = {};

    bool operator==(const IspParams&) const = default;
};

// How to process a frame. Rectangles are in pixels of the raw frame.
struct IspOptions {
    // Above 0 for still captures. The CPU then uses edge-aware interpolation and
    // spatial filtering for this total gain.
    double still_gain = 0.0;
    // Bin each 2x2 Bayer block to one pixel instead of interpolating: a
    // quarter of the pixels, for outputs that are scaled down anyway.
    bool half = false;
    // Size of the output relative to `region`. Only the GPU can scale; the CPU
    // delivers all pixels, or a quarter with `half`. For a little less than 1 the
    // edges are left out instead, see SoftIsp::region().
    double scale = 1.0;
    // Total gain of the frame, i.e. how noisy it is, and that of the sensor.
    double gain = 1.0;
    double analogue_gain = 1.0;
    // How much the sensor made of the light, in any unit; 0 when not known. Tells
    // changes of the exposure from those of the scene.
    double sensitivity = 0.0;
    // Time between frames, which the GPU has to keep up with; 0 for any.
    double frame_time_ms = 0.0;
    // The part of the frame to process; all of it when empty. It is widened to
    // whole Bayer blocks, see SoftIsp::region(). Always whole in the statistics
    // of colour, while AE meters what is visible.
    Rect region = {};
    // Spot for AE to meter; center-weighted over `region` when empty.
    Rect metering = {};
    // Where to measure IspStats::sharpness; empty for not at all.
    Rect focus = {};
};

// A minimal ISP for sensors that only deliver raw Bayer data. On the CPU:
//   1. black level, white balance and digital gain: one lookup table per
//      Bayer colour, from the raw sample to sRGB gamma 8 bit, or to linear
//      16 bit when a colour correction matrix is set;
//   2. demosaicing to RGB, then the matrix in the linear domain
//      and gamma, when set;
//   3. RGB to I420 (BT.601), with a little extra saturation when there is
//      no colour correction matrix.
// The frame is processed in strips that fit the caches, on several cores. The
// GPU does more, see GpuIsp: it corrects the lens and removes noise.
class SoftIsp {
  public:
    // Saturation applied to the chroma planes.
    static constexpr double kSaturation = 1.25;

    // `black_level` in the sensor's bit depth; nullopt: 16 at 8 bit (64 at
    // 10 bit), common to most sensors. `ccm` is a row-major 3x3 colour
    // correction matrix for white-balanced linear RGB. Both take precedence
    // over `tuning`, which may be null.
    explicit SoftIsp(std::optional<int> black_level = std::nullopt,
                     std::optional<std::array<double, 9>> ccm = std::nullopt,
                     std::unique_ptr<const Tuning> tuning = nullptr)
        : black_level_(black_level), ccm_(ccm), tuning_(std::move(tuning)) {}

    // Makes the images on `gpu` when possible.
    void UseGpu(std::unique_ptr<GpuIsp> gpu) { gpu_ = std::move(gpu); }
    bool uses_gpu() const { return gpu_ != nullptr && !gpu_failed_; }
    // To be called before the buffers of the frames seen so far are freed.
    void ReleaseBuffers() {
        if (gpu_ != nullptr) gpu_->ReleaseBuffers();
    }

    // Processes one frame of `format` (a Bayer format, see IsIspPixelFormat())
    // into `out`, and gathers its statistics. False if the frame is unusable.
    bool Process(const CaptureFormat& format, const CapturedFrame& frame, const IspParams& params,
                 I420Image* out, const IspOptions& options = {});

    // Makes the last image again, with more of the light than one exposure can show:
    // first starts with it, then merges frames of other exposures, and in the end
    // renders `out`. Only the GPU can do that. When any of this fails, the image that
    // there already is stays valid.
    bool StartHdr();
    // The same, but it shows what `frame` does, a shorter exposure in which nothing is
    // too bright. See MergeHdr().
    bool StartHdr(const CaptureFormat& format, const CapturedFrame& frame,
                  const IspOptions& options, double ratio);
    // `options` are those the frame would be processed with, `ratio` is how much more
    // the sensor made of the light in the first image.
    bool MergeHdr(const CaptureFormat& format, const CapturedFrame& frame,
                  const IspOptions& options, double ratio);
    // How much more the sensor made of the light in a frame than in the still image that was
    // processed last, by comparing the two. 0 when there is no telling.
    double MeasureLight(const CaptureFormat& format, const CapturedFrame& frame,
                        const IspOptions& options) const;
    // The light in the brightest parts of a frame, where 1 is the most it can show.
    double MeasureBrightest(const CaptureFormat& format, const CapturedFrame& frame,
                            const IspOptions& options) const;
    // `exposure`: how much brighter than the first image to make it.
    bool FinishHdr(double exposure, I420Image* out);

    // Null when there is none.
    const Tuning* tuning() const { return tuning_.get(); }
    const IspStats& stats() const { return stats_; }
    // The part of the raw frame the last output covers.
    const Rect& region() const { return region_; }

  private:
    // Calls `function` with a frame of another exposure.
    bool ForHdr(const CaptureFormat& format, const CapturedFrame& frame, const IspOptions& options,
                const std::function<bool(const GpuIsp::Job&)>& function);
    void BuildLuts(const BayerFormat& bayer, double black, const IspParams& params, bool still);
    // Fills `rendering_`, and `gamma_` for the CPU.
    void Develop(const IspParams& params, const IspOptions& options, int frame_width);

    const std::optional<int> black_level_;
    const std::optional<std::array<double, 9>> ccm_;
    const std::unique_ptr<const Tuning> tuning_;
    // For the current frame.
    Rendering rendering_;
    // Whether `rendering_.ccm` has to be applied.
    bool has_ccm_ = false;
    // The tone curve for 12 bit linear input.
    std::vector<uint8_t> gamma_;
    std::array<double, 7> gamma_tone_ = {};
    IspStats stats_;
    // Some samples of the last still image, for MeasureLight().
    std::vector<float> still_samples_;

    // Lookup tables by BayerColor, and what they were built for. With a
    // matrix the tables are linear 16 bit instead of gamma 8 bit.
    std::array<std::vector<uint8_t>, 4> luts_;
    std::array<std::vector<uint16_t>, 4> linear_luts_;
    std::optional<IspParams> lut_params_;
    int lut_bits_ = 0;
    double lut_black_ = 0.0;
    bool lut_linear_ = false;
    bool lut_still_ = false;

    // Where the raw samples of a frame are.
    struct Source {
        BayerFormat bayer;
        const uint8_t* data;
        uint32_t stride;
        int width;
        int height;
        double black;
        int white;
    };

    // Nothing if the frame is unusable.
    std::optional<Source> MakeSource(const CaptureFormat& format, const CapturedFrame& frame,
                                     double analogue_gain) const;
    static std::vector<float> SampleLight(const Source& source);
    void GatherStats(const Source& source, const IspOptions& options);
    // Fills the statistics of zones. `zone` gives the sums of one: red, green, blue
    // and the greens next to red, or null.
    void MeasureZones(const Source& source, int columns, int rows,
                      const std::function<const double*(int)>& zone);
    double MeasureSharpness(const Source& source, const Rect& region);
    bool SubmitToGpu(const Source& source, const CapturedFrame::Plane& plane,
                     const IspParams& params, const IspOptions& options, bool half, double scale);
    template <typename T>
    void ProcessFull(const Source& source, const std::array<std::vector<T>, 4>& luts,
                     const std::array<int32_t, 9>* ccm, bool still, I420Image* out);
    template <typename T>
    void ProcessHalf(const Source& source, const std::array<std::vector<T>, 4>& luts,
                     const std::array<int32_t, 9>* ccm, I420Image* out);
    void FilterPlane(uint8_t* pixels, int stride, int width, int height, int noise, bool sharpen);

    Rect region_;
    // Started with the first frame.
    std::unique_ptr<WorkerPool> pool_;
    // Stays after a failure, as images may refer to its memory.
    std::unique_ptr<GpuIsp> gpu_;
    bool gpu_failed_ = false;
};

// Demosaics an 8 bit Bayer mosaic of even width and height (at least 2x2)
// into libyuv ARGB. Exposed for the unit tests.
void DemosaicBilinear(const uint8_t* mosaic, int width, int height, const BayerFormat& format,
                      uint8_t* argb);

}  // namespace aidl::android::hardware::camera::mainline
