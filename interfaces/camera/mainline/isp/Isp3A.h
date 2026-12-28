/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstdint>
#include <optional>

#include "isp/SoftIsp.h"
#include "v4l2/Controls.h"

namespace aidl::android::hardware::camera::mainline {

// Auto exposure and white balance for the software ISP, from its statistics:
//   AWB: gray world over unclipped blocks, clamped to the illuminant locus.
//   AE:  brings the center-weighted luminance to the target, protecting
//        highlights, with the sensor's exposure
//        time first (V4L2_CID_EXPOSURE, within the current frame length, so
//        the frame rate stays), then its analogue gain (V4L2_CID_ANALOGUE_GAIN
//        or V4L2_CID_GAIN), then longer frames (V4L2_CID_VBLANK) if the fps
//        range allows them, then the ISP's digital gain.
// Changes are damped, and AE waits for a change to show in the frames
// (sensors apply them a frame or two late) before it measures again.
class Isp3A {
  public:
    // Mean linear luminance AE aims for, tuned slightly above 18% gray for indoor faces.
    static constexpr double kTargetLuminance = 0.24;
    // Deviation AE tolerates before it changes anything (as a ratio).
    static constexpr double kTolerance = 1.15;
    // Frames AE skips after a change.
    static constexpr int kSettleFrames = 2;
    static constexpr double kMaxDigitalGain = 4.0;
    static constexpr double kMinWhiteBalanceGain = 0.4;
    static constexpr double kMaxWhiteBalanceGain = 3.0;

    // `sensor` gets the exposure / gain controls; may be null, then only
    // digital gain is used.
    explicit Isp3A(ControlDevice* sensor, double target_luminance = kTargetLuminance)
        : sensor_(sensor), target_luminance_(target_luminance) {}

    // When streaming starts: reads the sensor's current exposure and gain,
    // and their ranges. `frame_height` is that of the sensor's mode, 0 if
    // frames can not be made longer.
    void Start(int32_t frame_height = 0);
    // Before streaming stops: undoes longer frames.
    void Stop();
    void SetLocks(bool ae, bool awb);
    // Exposure compensation. Applied at once, also with AE locked.
    void SetAeCompensation(double ev);
    // How much longer than now frames may get in the dark, 1 for not at all.
    void SetMaxFrameScale(double scale);
    // AE meters a spot now: it matters more than highlights elsewhere.
    // `changed` when it is not the one of the last frame.
    void SetSpotMetering(bool spot, bool changed);

    // Feeds the statistics of a frame.
    void Update(const IspStats& stats);

    const IspParams& params() const { return params_; }
    // Exposure as a fraction of the frame, from the exposure control range;
    // 0.5 when the sensor has no exposure control. Nominal, uncalibrated.
    double exposure_fraction() const;
    // Analogue gain over its minimum, times digital gain. Nominal.
    double gain_factor() const;
    // That of the sensor alone.
    double analogue_gain() const;
    // Share of a frame it takes to read all rows.
    double readout_fraction() const;
    // Duration of a frame relative to the one streaming started with.
    double frame_scale() const;
    // Whether AE got as close to its target as it can.
    bool converged() const { return converged_; }

  private:
    // Applies a new total exposure (exposure lines x analogue gain factor x
    // digital gain, relative to the current one).
    void Expose(double ratio);
    // Sets the vertical blanking for frames `scale` times as long.
    void SetFrameScale(double scale);

    ControlDevice* const sensor_;
    const double target_luminance_;
    double compensation_ = 1.0;
    IspParams params_;
    bool ae_lock_ = false;
    bool awb_lock_ = false;
    bool awb_started_ = false;
    int settle_frames_ = 0;
    bool spot_ = false;
    bool converged_ = false;

    // Sensor controls, when it has them.
    std::optional<ControlRange> exposure_range_;
    int32_t exposure_ = 0;
    // Frame length in lines: what streaming started with, and the blanking
    // that makes it up together with the height; 0 when it can not change.
    int32_t frame_height_ = 0;
    int32_t base_vblank_ = 0;
    int32_t vblank_ = 0;
    // Exposure limit within the initial frame length.
    int32_t base_max_exposure_ = 0;
    double max_frame_scale_ = 1.0;
    uint32_t gain_id_ = 0;
    std::optional<ControlRange> gain_range_;
    int32_t gain_ = 0;
};

}  // namespace aidl::android::hardware::camera::mainline
