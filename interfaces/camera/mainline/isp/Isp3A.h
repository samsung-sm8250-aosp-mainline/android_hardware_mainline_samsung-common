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
//        or V4L2_CID_GAIN), then the ISP's digital gain.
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
    // and their ranges.
    void Start();
    void SetLocks(bool ae, bool awb);
    void SetAeCompensation(int32_t steps);

    // Feeds the statistics of a frame.
    void Update(const IspStats& stats);

    const IspParams& params() const { return params_; }
    // Exposure as a fraction of the frame, from the exposure control range;
    // 0.5 when the sensor has no exposure control. Nominal, uncalibrated.
    double exposure_fraction() const;
    // Analogue gain over its minimum, times digital gain. Nominal.
    double gain_factor() const;

  private:
    // Applies a new total exposure (exposure lines x analogue gain factor x
    // digital gain, relative to the current one).
    void Expose(double ratio);

    ControlDevice* const sensor_;
    const double target_luminance_;
    double compensation_ = 1.0;
    IspParams params_;
    bool ae_lock_ = false;
    bool awb_lock_ = false;
    bool awb_started_ = false;
    int settle_frames_ = 0;

    // Sensor controls, when it has them.
    std::optional<ControlRange> exposure_range_;
    int32_t exposure_ = 0;
    uint32_t gain_id_ = 0;
    std::optional<ControlRange> gain_range_;
    int32_t gain_ = 0;
};

}  // namespace aidl::android::hardware::camera::mainline
