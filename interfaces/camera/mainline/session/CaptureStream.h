/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <future>
#include <memory>
#include <optional>

#include <android-base/result.h>

#include "convert/Image.h"
#include "device/StreamPlanner.h"
#include "isp/GpuClock.h"
#include "isp/Isp3A.h"
#include "isp/SoftIsp.h"
#include "session/DeviceControls.h"
#include "session/FocusControl.h"
#include "session/HdrPlan.h"
#include "session/PipelineController.h"
#include "session/RequestSettings.h"
#include "v4l2/VideoDevice.h"

namespace aidl::android::hardware::camera::mainline {

// The capture device of a session: streams in the capture mode of the
// current stream configuration and turns frames into I420 images.
// One raw Bayer frame, unpacked to 16 bit samples in sensor order.
struct RawFrame {
    Size size;
    std::vector<uint16_t> samples;
};

// Nominal sensor settings of the last frame, for result metadata.
struct SensorSettings {
    int32_t sensitivity = 100;
    int64_t exposure_time_ns = 0;
    int64_t frame_duration_ns = 0;
    float color_gains[4] = {1.0f, 1.0f, 1.0f, 1.0f};
};

class CaptureStream {
  public:
    // `pipeline` is set for a sensor behind a media controller; the pipeline
    // is configured before the video node, and the sensor gets the camera
    // controls. Raw Bayer capture modes go through the software ISP, with
    // `black_level`, `ccm` and `tuning` for SoftIsp, `ae_target` for Isp3A.
    CaptureStream(std::unique_ptr<VideoDevice> device,
                  std::unique_ptr<PipelineController> pipeline = nullptr,
                  std::optional<int> black_level = std::nullopt,
                  std::optional<double> ae_target = std::nullopt,
                  std::optional<std::array<double, 9>> ccm = std::nullopt,
                  std::unique_ptr<const Tuning> tuning = nullptr);
    ~CaptureStream();

    // Sets the capture mode for the next frames. Stops streaming; the next
    // Capture() starts again.
    void Configure(const CaptureMode& mode);

    // Applies the settings of a request, (re)starting streaming if needed
    // (e.g. the frame interval has to change).
    ::android::base::Result<void> Prepare(const RequestSettings& settings);

    // Processes raw Bayer frames on the GPU, if there is a suitable one. It is
    // opened in the background, which takes about as long as starting to stream.
    // `devfreq`: see GpuClock.
    void UseGpu(const std::string& devfreq);

    // For raw Bayer capture modes, what the next frames are needed for:
    // `region` of the frame (see size()), and the resolution that is enough,
    // relative to the frame. The rest may be left out, which saves a lot of time.
    void SetView(const Rect& region, double scale);

    // Waits for the next usable frame and converts it into `image`. Returns
    // its CLOCK_BOOTTIME timestamp. Frames the driver flags as corrupt or
    // that fail to decode are skipped, and so are frames that started before
    // `not_before_ns` (CLOCK_MONOTONIC, e.g. before the flash came on).
    // ENODEV means the device is gone.
    // `raw`, when set and the capture mode is raw Bayer, also receives the
    // unpacked sensor samples of the same frame.
    ::android::base::Result<int64_t> Capture(I420Image* image, int64_t not_before_ns = 0,
                                             RawFrame* raw = nullptr);
    // An HDR image is made of several raw frames, see HdrPlan. StartHdr() tells the sensor
    // to expose those after the next one or two differently. Capture() then returns one
    // with the usual exposure, and FinishHdr() waits for the others and makes the same
    // image of them. False if that was not possible, which leaves it as it is.
    void StartHdr();
    ::android::base::Result<bool> FinishHdr(I420Image* image);

    SensorSettings sensor_settings() const { return last_settings_; }
    // Where `region` of the frame is in the last image.
    Rect ToImage(const Rect& region) const;
    // Whether auto exposure is done adapting, as far as known.
    bool ae_converged() const { return !raw_ || isp_3a_.converged(); }
    // Whether an image that is dark needs more light, as far as known. Otherwise it is dark to
    // keep something bright in it, like a window.
    bool short_of_light() const { return !raw_ || isp_3a_.effort() > kShortOfLight; }

    void Stop();

    const CaptureMode& mode() const { return mode_; }
    // Size of the captured frames.
    Size size() const { return frame_size_; }
    uint8_t af_state() const { return focus_control_.af_state(); }
    uint8_t lens_state() const { return focus_control_.lens_state(); }

  private:
    // Of what the sensor can do, see Isp3A::effort().
    static constexpr double kShortOfLight = 0.5;

    std::unique_ptr<VideoDevice> device_;
    std::unique_ptr<PipelineController> pipeline_;
    ControlDevice* const sensor_;
    DeviceControls controls_;
    FocusControl focus_control_;
    // For raw Bayer capture modes.
    SoftIsp isp_;
    // Until it is handed to isp_.
    std::future<std::unique_ptr<GpuIsp>> gpu_;
    std::optional<GpuClock> gpu_clock_;
    Isp3A isp_3a_;
    bool raw_ = false;
    IspOptions view_;
    // The part of the frame in the last image, and the size of that.
    Rect image_region_;
    Size image_size_;
    std::array<float, 4> metering_region_ = {0.0f, 0.0f, 0.0f, 0.0f};
    bool ae_locked_ = false;
    bool still_capture_ = false;
    // Set between StartHdr() and FinishHdr().
    std::optional<HdrPlan> hdr_plan_;
    // Differs from the mode's size when a pipeline stage scales.
    Size frame_size_;
    CaptureMode mode_;
    std::optional<CaptureFormat> format_;
    bool Convert(const CapturedFrame& frame, I420Image* image);
    // What to know about the exposure of the current frame.
    void SetExposure(IspOptions* options) const;
    int64_t FrameDurationNs() const;
    SensorSettings CurrentSettings() const;
    SensorSettings last_settings_;
    Fraction requested_interval_;
    Fraction interval_;
};

}  // namespace aidl::android::hardware::camera::mainline
