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

#include <android-base/logging.h>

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
                             std::optional<std::array<double, 9>> ccm)
    : device_(std::move(device)),
      pipeline_(std::move(pipeline)),
      sensor_(pipeline_ != nullptr ? pipeline_->sensor()
                                   : static_cast<ControlDevice*>(device_.get())),
      controls_(sensor_),
      focus_control_(pipeline_ != nullptr ? pipeline_->lens() : nullptr),
      isp_(black_level, ccm),
      isp_3a_(sensor_, ae_target.value_or(Isp3A::kTargetLuminance)) {}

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
    raw_ = IsIspPixelFormat(mode.fourcc);
}

Result<void> CaptureStream::Prepare(const RequestSettings& settings) {
    const Fraction target = ChooseFrameInterval(mode_.intervals, settings.fps_range[1]);

    if (!device_->IsStreaming() || !SameInterval(target, requested_interval_)) {
        device_->StopStreaming();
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
        if (auto started = device_->StartStreaming(kPipelineMaxDepth); !started.ok()) {
            return started.error();
        }
        if (raw_) isp_3a_.Start();
        focus_control_.Start();
        LOG(INFO) << device_->Info().name << ": capturing " << FourccToString(mode_.fourcc) << " "
                  << frame_size_.width << "x" << frame_size_.height << " at "
                  << interval_.denominator / std::max(interval_.numerator, 1u) << " fps";
    }

    still_capture_ = settings.still_capture;
    focus_control_.SetFrameDurationNs(interval_.ToNanoseconds());
    focus_control_.Prepare(settings);
    const bool freeze_3a = focus_control_.Freeze3A();
    controls_.SetConstantFrameRate(settings.fps_range[0] == settings.fps_range[1]);
    controls_.SetAeLock(settings.ae_lock || freeze_3a);
    controls_.SetAwbLock(settings.awb_lock || freeze_3a);
    isp_3a_.SetLocks(settings.ae_lock || freeze_3a, settings.awb_lock || freeze_3a);
    isp_3a_.SetAeCompensation(settings.ae_compensation);
    return {};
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

        if (frame->timestamp_ns > 0 && frame->timestamp_ns < not_before_ns &&
            stale++ < kMaxStaleFrames) {
            // Let AE/AWB adapt to the lit flash while waiting out the
            // settle time, instead of metering only the pre-flash.
            if (raw_ && frame->timestamp_ns >= not_before_ns - FlashControl::kSettleNs &&
                isp_.Process(*format_, *frame, isp_3a_.params(), image)) {
                isp_3a_.Update(isp_.stats());
            }
            if (auto queued = device_->QueueFrame(frame->index); !queued.ok()) {
                if (queued.error().code().value() == ENODEV) return queued.error();
                LOG(WARNING) << queued.error().message();
            }
            --attempt;
            continue;
        }

        const double still_gain = raw_ && still_capture_ ? isp_3a_.gain_factor() : 0.0;
        const bool converted =
                raw_ ? isp_.Process(*format_, *frame, isp_3a_.params(), image, still_gain)
                     : ConvertToI420(*format_, *frame, image);
        if (converted) {
            if (raw != nullptr && raw_) CopyRaw(*format_, *frame, frame_size_, raw);
            last_settings_ = CurrentSettings();
            if (raw_) isp_3a_.Update(isp_.stats());
            focus_control_.Update(focus_control_.MeasureSharpnessInRegion(*image),
                                  frame->timestamp_ns);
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
    device_->StopStreaming();
}

SensorSettings CaptureStream::CurrentSettings() const {
    SensorSettings settings;
    settings.frame_duration_ns = interval_.ToNanoseconds();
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
