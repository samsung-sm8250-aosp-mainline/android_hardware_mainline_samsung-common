/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Capture"

#include "session/CaptureStream.h"

#include <time.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <iterator>
#include <string>
#include <utility>

#include <android-base/logging.h>
#include <android-base/stringprintf.h>

#include "convert/FormatConverter.h"
#include "device/CameraDescription.h"
#include "isp/BayerFormat.h"
#include "session/FlashControl.h"
#include "v4l2/PixelFormats.h"

namespace aidl::android::hardware::camera::mainline {

namespace {

using ::android::base::Error;
using ::android::base::Result;

// Frames to skip at most (corrupt or undecodable) before giving up on a
// request.
constexpr int kMaxSkippedFrames = 4;
// Frames older than requested to skip at most (frames queued before the flash
// came on, plus its settling time).
constexpr int kMaxStaleFrames = 30;

// Frames to wait for until an HDR image is complete, at most: the sensor needs two to
// change the exposure, and some may get lost.
constexpr int kMaxHdrFrames = 24;
// Stops from which on the light in a frame is not what it should be, rather than measured
// badly.
constexpr double kSureStops = 0.15;

// Shortest time to wait for a frame; some devices take a while to deliver the
// first one after streaming starts.
constexpr std::chrono::milliseconds kMinFrameTimeout{1500};

int64_t Now(clockid_t clock) {
    timespec ts;
    clock_gettime(clock, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1'000'000'000LL + ts.tv_nsec;
}

bool SameInterval(const Fraction& a, const Fraction& b) {
    return static_cast<uint64_t>(a.numerator) * b.denominator ==
           static_cast<uint64_t>(b.numerator) * a.denominator;
}

// A sensor drops frames while the driver has no buffer for them. Beyond 60 fps
// it takes only a short delay to use up the usual ones.
uint32_t CaptureBuffers(const Fraction& interval) {
    constexpr int64_t kShortFrameNs = 1'000'000'000LL / 65;
    return interval.ToNanoseconds() < kShortFrameNs ? 2 * kPipelineMaxDepth : kPipelineMaxDepth;
}

void CopyRaw(const CaptureFormat& format, const CapturedFrame& frame, Size size, RawFrame* out) {
    const auto bayer = GetBayerFormat(format.fourcc);
    if (!bayer || frame.planes.size() != 1 || format.planes.size() != 1 ||
        size.width <= 0 || size.height <= 0 || (size.width & 1) || (size.height & 1) ||
        static_cast<uint32_t>(size.width) != format.width ||
        static_cast<uint32_t>(size.height) != format.height) {
        return;
    }
    const size_t row_bytes = bayer->RowBytes(format.width);
    const size_t stride = std::max<size_t>(format.planes[0].bytes_per_line, row_bytes);
    const auto& plane = frame.planes[0];
    if (!plane.data || !row_bytes || plane.bytes_used < row_bytes ||
        format.height - 1 > (plane.bytes_used - row_bytes) / stride) {
        return;
    }
    out->samples.resize(static_cast<size_t>(format.width) * format.height);
    for (size_t row = 0; row < format.height; ++row) {
        UnpackBayerRow(*bayer, plane.data + row * stride, format.width,
                       out->samples.data() + row * format.width);
    }
    out->size = size;
}

}  // namespace

CaptureStream::CaptureStream(std::unique_ptr<VideoDevice> device,
                             std::unique_ptr<PipelineController> pipeline,
                             std::optional<int> black_level, std::optional<double> ae_target,
                             std::optional<std::array<double, 9>> ccm,
                             std::unique_ptr<const Tuning> tuning)
    : device_(std::move(device)),
      pipeline_(std::move(pipeline)),
      sensor_(pipeline_ != nullptr ? pipeline_->sensor()
                                   : static_cast<ControlDevice*>(device_.get())),
      controls_(sensor_),
      focus_control_(pipeline_ != nullptr ? pipeline_->lens() : nullptr),
      isp_(black_level, ccm, std::move(tuning)),
      isp_3a_(sensor_, ae_target.value_or(Isp3A::kTargetLuminance), isp_.tuning()) {}

CaptureStream::~CaptureStream() {
    Stop();
}

void CaptureStream::Configure(const CaptureMode& mode) {
    Stop();
    mode_ = mode;
    frame_size_ = mode.size;
    format_.reset();
    requested_interval_ = {};
    interval_ = {};
    last_settings_ = {};
    hdr_plan_.reset();
    raw_ = IsIspPixelFormat(mode.fourcc);
    view_ = {};
    image_region_ = {};
    image_size_ = {};
}

void CaptureStream::UseGpu(const std::string& devfreq) {
    gpu_clock_.emplace(devfreq);
    gpu_ = std::async(std::launch::async, &GpuIsp::Create);
}

Result<void> CaptureStream::Prepare(const RequestSettings& settings) {
    const Fraction target = ChooseFrameInterval(mode_.intervals, settings.fps_range[1]);

    if (!device_->IsStreaming() || !SameInterval(target, requested_interval_)) {
        Stop();
        if (!format_.has_value()) {
            frame_size_ = mode_.size;
            if (pipeline_ != nullptr) {
                auto size = pipeline_->Configure(mode_.fourcc, mode_.size);
                if (!size.ok()) return size.error();
                frame_size_ = *size;
            }
            auto format = device_->SetFormat(mode_.fourcc, static_cast<uint32_t>(frame_size_.width),
                                             static_cast<uint32_t>(frame_size_.height));
            if (!format.ok()) return format.error();
            format_ = *format;
            controls_.Reset();
        }
        // Behind a media controller the sensor sets the pace.
        auto applied = pipeline_ != nullptr ? pipeline_->SetFrameInterval(target)
                                            : device_->SetFrameInterval(target);
        if (applied.ok()) {
            LOG(DEBUG) << device_->Info().name << ": frame interval " << applied->numerator << "/"
                       << applied->denominator;
        } else {
            LOG(DEBUG) << applied.error().message();
        }
        requested_interval_ = target;
        interval_ = applied.ok() && applied->ToNanoseconds() > 0 ? *applied : target;
        if (auto started = device_->StartStreaming(CaptureBuffers(interval_)); !started.ok()) {
            return started.error();
        }
        if (raw_ && gpu_clock_.has_value()) gpu_clock_->Raise();
        // Only a sensor of its own has a frame length to change.
        if (raw_) {
            isp_3a_.Start(pipeline_ != nullptr ? mode_.size.height : 0, interval_.ToNanoseconds(),
                          Now(CLOCK_MONOTONIC));
        }
        focus_control_.Start();
        LOG(INFO) << device_->Info().name << ": capturing " << FourccToString(mode_.fourcc) << " "
                  << frame_size_.width << "x" << frame_size_.height << " at "
                  << interval_.denominator / std::max(interval_.numerator, 1u) << " fps";
    }

    still_capture_ = settings.still_capture;
    const auto duration = static_cast<double>(FrameDurationNs());
    focus_control_.SetTiming(static_cast<int64_t>(duration * isp_3a_.exposure_fraction()),
                             static_cast<int64_t>(duration * isp_3a_.readout_fraction()),
                             static_cast<int64_t>(duration));
    focus_control_.Prepare(settings);
    ae_locked_ = settings.ae_lock;
    controls_.SetConstantFrameRate(settings.fps_range[0] == settings.fps_range[1]);
    controls_.SetAeLock(ae_locked_);
    controls_.SetAwbLock(settings.awb_lock);
    if (raw_) {
        const auto& spot = settings.ae_region;
        const auto width = static_cast<float>(frame_size_.width);
        const auto height = static_cast<float>(frame_size_.height);
        view_.metering = {static_cast<int32_t>(spot[0] * width),
                          static_cast<int32_t>(spot[1] * height),
                          static_cast<int32_t>((spot[2] - spot[0]) * width),
                          static_cast<int32_t>((spot[3] - spot[1]) * height)};
        isp_3a_.SetSpotMetering(view_.metering.width > 0 && view_.metering.height > 0,
                                spot != metering_region_);
        metering_region_ = spot;
        isp_3a_.SetLocks(ae_locked_, settings.awb_lock);
        // Down to the lowest frame rate that was asked for.
        const double longest = settings.fps_range[0] > 0 ? 1e9 / settings.fps_range[0] : 0.0;
        const auto shortest = static_cast<double>(interval_.ToNanoseconds());
        isp_3a_.SetMaxFrameScale(shortest > 0.0 ? longest / shortest : 1.0);
        isp_3a_.SetAeCompensation(static_cast<double>(settings.ae_compensation) /
                                  kAeCompensationStepsPerEv);
    }
    return {};
}

void CaptureStream::SetView(const Rect& region, double scale) {
    view_.region = region;
    // No less than half, which is what one pixel per Bayer block gives.
    view_.half = scale <= 0.5;
    view_.scale = std::max(scale, 0.5);
}

Rect CaptureStream::ToImage(const Rect& region) const {
    if (!raw_ || image_region_.width <= 0 || image_region_.height <= 0) return region;
    const auto map = [](int32_t value, int32_t to, int32_t from) {
        return static_cast<int32_t>(static_cast<int64_t>(value) * to / from);
    };
    const Size& size = image_size_;
    Rect result = {map(region.x - image_region_.x, size.width, image_region_.width),
                   map(region.y - image_region_.y, size.height, image_region_.height),
                   map(region.width, size.width, image_region_.width),
                   map(region.height, size.height, image_region_.height)};
    result.width = std::clamp(result.width, 2, std::max(size.width, 2));
    result.height = std::clamp(result.height, 2, std::max(size.height, 2));
    result.x = std::clamp(result.x, 0, std::max(size.width - result.width, 0));
    result.y = std::clamp(result.y, 0, std::max(size.height - result.height, 0));
    return result;
}

bool CaptureStream::Convert(const CapturedFrame& frame, I420Image* image) {
    if (!raw_) return ConvertToI420(*format_, frame, image);
    if (gpu_.valid()) isp_.UseGpu(gpu_.get());
    IspOptions options = view_;
    SetExposure(&options);
    if (focus_control_.has_lens() && !still_capture_) {
        const auto width = static_cast<float>(frame_size_.width);
        const auto height = static_cast<float>(frame_size_.height);
        const Rect& region = view_.region;
        if (region.width > 0 && region.height > 0) {
            focus_control_.SetView({region.x / width, region.y / height,
                                    (region.x + region.width) / width,
                                    (region.y + region.height) / height});
        } else {
            focus_control_.SetView({0.0f, 0.0f, 1.0f, 1.0f});
        }
        const std::array<float, 4> window = focus_control_.window();
        options.focus = {static_cast<int32_t>(window[0] * width),
                         static_cast<int32_t>(window[1] * height),
                         static_cast<int32_t>((window[2] - window[0]) * width),
                         static_cast<int32_t>((window[3] - window[1]) * height)};
    }
    options.still_gain = still_capture_ ? options.gain : 0.0;
    if (!still_capture_) {
        options.frame_time_ms = static_cast<double>(interval_.ToNanoseconds()) / 1e6;
    }
    if (!isp_.Process(*format_, frame, isp_3a_.params(), image, options)) return false;

    // Stills are processed differently, and do not take part in AF.
    if (!still_capture_ && !(isp_.region() == image_region_)) {
        // The sharpness is that of the raw frame, whatever the size of the image.
        focus_control_.Rebase();
    }
    image_size_ = image->size();
    image_region_ = isp_.region();
    return true;
}

void CaptureStream::SetExposure(IspOptions* options) const {
    options->gain = isp_3a_.gain_factor();
    options->analogue_gain = isp_3a_.analogue_gain();
    options->sensitivity = isp_3a_.sensitivity();
}

void CaptureStream::StartHdr() {
    hdr_plan_.reset();
    if (!raw_ || !isp_3a_.can_bracket()) return;
    // The last frame of the preview tells what to expect.
    const IspStats& stats = isp_.stats();
    hdr_plan_.emplace(stats.valid ? stats.saturated : 1.0, isp_3a_.analogue_gain(),
                      isp_3a_.params().digital_gain);
    isp_3a_.StopBracket();
    isp_3a_.StartBracket(hdr_plan_->exposures());
}

Result<bool> CaptureStream::FinishHdr(I420Image* image) {
    if (!hdr_plan_.has_value()) return false;
    HdrPlan plan = *std::exchange(hdr_plan_, std::nullopt);
    const int64_t start = Now(CLOCK_MONOTONIC);
    const double sensitivity = isp_3a_.sensitivity();
    // Only as much as it takes to be useful.
    const double exposure = std::pow(std::min(isp_3a_.held_back(), 2.0), 0.8);
    const auto timeout = std::max(
            kMinFrameTimeout, std::chrono::milliseconds(3 * interval_.ToNanoseconds() / 1'000'000));
    int merged = 0;
    bool ok = true;
    std::string log;
    for (int i = 0; i < kMaxHdrFrames && ok && !plan.done(); ++i) {
        auto frame = device_->DequeueFrame(timeout);
        if (!frame.ok()) {
            isp_3a_.StopBracket();
            return frame.error();
        }
        isp_3a_.BeginFrame(frame->timestamp_ns, Now(CLOCK_MONOTONIC));
        if (!frame->error) {
            IspOptions options;
            SetExposure(&options);
            // When the sensor is told does not say for sure which frame shows it first, and the
            // gain may even change a frame before or after the exposure time. A reference that is
            // not what it seems to be would spoil the photo: trust what it looks like.
            const double told = isp_3a_.sensitivity();
            const double seen = isp_.MeasureLight(*format_, *frame, options) * sensitivity;
            isp_3a_.CorrectSensitivity(seen);
            SetExposure(&options);
            double light = isp_3a_.sensitivity();
            if (seen > 0.0 && std::abs(std::log2(seen / light)) > kSureStops) light = seen;
            if (light != told) {
                LOG(DEBUG) << device_->Info().name << ": a frame has " << light / told
                           << " times the exposure it should have";
            }
            const double ratio = sensitivity / light;
            const size_t planned = plan.exposures().size();
            const HdrPlan::Use use = plan.Next(isp_3a_.bracket(), [&] {
                return isp_.MeasureBrightest(*format_, *frame, options) * ratio;
            });
            const auto& exposures = plan.exposures();
            isp_3a_.StartBracket(
                    {exposures.begin() + static_cast<ptrdiff_t>(planned), exposures.end()});
            if (use == HdrPlan::Use::kReference) {
                ok = isp_.StartHdr(*format_, *frame, options, ratio);
            } else if (use == HdrPlan::Use::kMerge) {
                ok = (merged > 0 || isp_.StartHdr()) &&
                     isp_.MergeHdr(*format_, *frame, options, ratio);
            }
            if (use != HdrPlan::Use::kSkip) {
                ++merged;
                log += ::android::base::StringPrintf(
                        " %+.1f%s", -std::log2(ratio),
                        use == HdrPlan::Use::kReference ? " (reference)" : "");
            }
        }
        if (auto queued = device_->QueueFrame(frame->index); !queued.ok()) {
            if (queued.error().code().value() == ENODEV) return queued.error();
            LOG(WARNING) << queued.error().message();
        }
    }
    isp_3a_.StopBracket();
    const bool done = ok && merged > 0 && isp_.FinishHdr(exposure, image);
    LOG(INFO) << device_->Info().name << ": HDR of " << merged << " frames:" << log << " EV, "
              << exposure << " times as bright, in " << (Now(CLOCK_MONOTONIC) - start) / 1'000'000
              << " ms" << (done ? "" : ": failed");
    return done;
}

Result<int64_t> CaptureStream::Capture(I420Image* image, int64_t not_before_ns, RawFrame* raw) {
    if (raw != nullptr) {
        raw->size = {};
        raw->samples.clear();
    }
    if (!format_.has_value() || !device_->IsStreaming()) {
        return Error(EINVAL) << device_->Info().name << ": not streaming";
    }
    const auto timeout = std::max(
            kMinFrameTimeout, std::chrono::milliseconds(3 * interval_.ToNanoseconds() / 1'000'000));

    int stale = 0;
    for (int attempt = 0; attempt <= kMaxSkippedFrames; ++attempt) {
        auto frame = device_->DequeueFrame(timeout);
        if (!frame.ok()) return frame.error();
        if (raw_) isp_3a_.BeginFrame(frame->timestamp_ns, Now(CLOCK_MONOTONIC));

        if (frame->timestamp_ns > 0 && frame->timestamp_ns < not_before_ns &&
            stale++ < kMaxStaleFrames) {
            // Let AE/AWB adapt to the lit flash while waiting out the
            // settle time, instead of metering only the pre-flash.
            if (raw_ && frame->timestamp_ns >= not_before_ns - FlashControl::kSettleNs &&
                Convert(*frame, image)) {
                isp_3a_.Hurry();
                isp_3a_.Update(isp_.stats());
            }
            if (auto queued = device_->QueueFrame(frame->index); !queued.ok()) {
                if (queued.error().code().value() == ENODEV) return queued.error();
                LOG(WARNING) << queued.error().message();
            }
            --attempt;
            continue;
        }

        // One that is left from an HDR image.
        if (raw_ && isp_3a_.bracket() >= 0 && stale++ < kMaxStaleFrames) {
            if (auto queued = device_->QueueFrame(frame->index); !queued.ok()) {
                if (queued.error().code().value() == ENODEV) return queued.error();
                LOG(WARNING) << queued.error().message();
            }
            --attempt;
            continue;
        }

        const bool converted = Convert(*frame, image);
        if (converted) {
            if (raw != nullptr && raw_) CopyRaw(*format_, *frame, frame_size_, raw);
            last_settings_ = CurrentSettings();
            if (raw_) isp_3a_.Update(isp_.stats());
            if (!raw_) {
                focus_control_.Update(focus_control_.MeasureSharpnessInRegion(*image),
                                      frame->timestamp_ns);
            } else if (!still_capture_) {
                focus_control_.Update(isp_.stats().sharpness, frame->timestamp_ns,
                                      ae_locked_ || isp_3a_.converged());
            }
        }
        int64_t timestamp = Now(CLOCK_BOOTTIME);
        if (frame->timestamp_ns > 0) {
            // V4L2 uses CLOCK_MONOTONIC, Android CLOCK_BOOTTIME.
            timestamp = frame->timestamp_ns + (timestamp - Now(CLOCK_MONOTONIC));
        }

        if (auto queued = device_->QueueFrame(frame->index); !queued.ok()) {
            if (queued.error().code().value() == ENODEV) return queued.error();
            LOG(WARNING) << queued.error().message();
        }
        if (converted) return timestamp;
    }
    return Error(EIO) << device_->Info().name << ": no usable frame";
}

void CaptureStream::Stop() {
    if (raw_ && device_->IsStreaming()) isp_3a_.Stop();
    isp_.ReleaseBuffers();
    device_->StopStreaming();
    if (gpu_clock_.has_value()) gpu_clock_->Restore();
}

int64_t CaptureStream::FrameDurationNs() const {
    const double scale = raw_ ? isp_3a_.frame_scale() : 1.0;
    return static_cast<int64_t>(static_cast<double>(interval_.ToNanoseconds()) * scale);
}

SensorSettings CaptureStream::CurrentSettings() const {
    SensorSettings settings;
    settings.frame_duration_ns = FrameDurationNs();
    settings.exposure_time_ns =
            static_cast<int64_t>(settings.frame_duration_ns * isp_3a_.exposure_fraction());
    settings.sensitivity =
            std::clamp(static_cast<int32_t>(std::lround(100.0 * isp_3a_.gain_factor())), 100, 6400);
    const IspParams& params = isp_3a_.params();
    settings.color_gains[0] = static_cast<float>(params.red_gain);
    settings.color_gains[1] = 1.0f;
    settings.color_gains[2] = 1.0f;
    settings.color_gains[3] = static_cast<float>(params.blue_gain);
    return settings;
}

}  // namespace aidl::android::hardware::camera::mainline
