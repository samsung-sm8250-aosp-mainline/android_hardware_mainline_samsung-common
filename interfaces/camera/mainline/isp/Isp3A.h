/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

#include "isp/FlickerDetector.h"
#include "isp/SoftIsp.h"
#include "isp/Tuning.h"
#include "v4l2/Controls.h"

namespace aidl::android::hardware::camera::mainline {

// Auto exposure and white balance for the software ISP, from its statistics:
//   AWB: the mean of what may be white, i.e. has about the colour of a real
//        light according to the calibration. Without one: gray world over
//        unclipped blocks, clamped to the illuminant locus.
//   AE:  brings the center-weighted luminance to the target, protecting
//        highlights, with the sensor's exposure time first (V4L2_CID_EXPOSURE,
//        within the current frame length, so the frame rate stays), then its
//        analogue gain (V4L2_CID_ANALOGUE_GAIN or V4L2_CID_GAIN), then longer
//        frames (V4L2_CID_VBLANK) if the fps range allows them, then the ISP's
//        digital gain. Exposure times are multiples of the period of mains
//        powered light, where possible.
// Sensors apply changes two or three frames later. Isp3A knows which frame shows
// which settings, so that the digital gain changes with them, and AE need not
// wait before it measures again. It gets to its target gradually.
class Isp3A {
  public:
    // Mean linear luminance AE aims for, tuned slightly above 18% gray for indoor faces.
    static constexpr double kTargetLuminance = 0.24;
    static constexpr double kMaxDigitalGain = 4.0;
    static constexpr double kMinWhiteBalanceGain = 0.4;
    static constexpr double kMaxWhiteBalanceGain = 3.0;

    // `sensor` gets the exposure / gain controls; may be null, then only
    // digital gain is used. `tuning` has to stay; may be null.
    explicit Isp3A(ControlDevice* sensor, double target_luminance = kTargetLuminance,
                   const Tuning* tuning = nullptr)
        : sensor_(sensor), target_luminance_(target_luminance), tuning_(tuning) {}

    // When streaming starts: reads the sensor's current exposure and gain,
    // and their ranges. `frame_height` is that of the sensor's mode, 0 if
    // frames can not be made longer, and `frame_ns` the time between them. The
    // brightness is that from before, when there was one.
    void Start(int32_t frame_height = 0, int64_t frame_ns = 0, int64_t now_ns = 0);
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

    // A frame arrived whose readout ended at `timestamp_ns`: from now on
    // params() and the like are about it. Also passes on what Update() decided,
    // which is best done right after the end of a frame: at any other time, the
    // next one may start between two of the changes.
    void BeginFrame(int64_t timestamp_ns, int64_t now_ns);
    // Feeds the statistics of this frame.
    void Update(const IspStats& stats);
    // Exposes the next frames with other multiples of the light, one after the other,
    // and then as before again. Neither gets the sensor more gain nor the frames
    // longer than now. While they come in, only BeginFrame() should be called. More can be
    // added until StopBracket(), which leaves out what the sensor has not been told yet.
    void StartBracket(const std::vector<double>& multiples);
    void StopBracket() {
        multiples_.clear();
        next_multiple_ = 0;
    }
    // Which of these the current frame has, or -1.
    int bracket() const { return shown_.bracket; }
    // What the sensor made of the light in the current frame turned out to be `seen` rather
    // than sensitivity(): it was told too late, or sooner than expected. Takes the exposure
    // before or after when that fits a lot better.
    void CorrectSensitivity(double seen);
    // Whether the sensor can do that.
    bool can_bracket() const { return exposure_range_.has_value() && line_ns_ > 0.0; }
    // How much brighter AE would have made the image without highlights to protect.
    double held_back() const { return held_back_; }
    // How much of what the sensor can do without longer frames AE makes use of. Little of it
    // when there is enough light, also when the image is dark for the sake of highlights.
    double effort() const;

    // The light changes a lot now, e.g. from a flash: follow at once.
    void Hurry() { started_ = false; }

    const IspParams& params() const { return params_; }
    // Exposure as a fraction of the frame, from the exposure control range;
    // 0.5 when the sensor has no exposure control. Nominal, uncalibrated.
    double exposure_fraction() const;
    // Analogue gain over its minimum, times digital gain. Nominal.
    double gain_factor() const;
    // That of the sensor alone.
    double analogue_gain() const { return shown_.gain; }
    // How much the sensor makes of the light: exposure times analogue gain.
    double sensitivity() const { return shown_.exposure * shown_.gain; }
    // Share of a frame it takes to read all rows. Some sensors take longer than
    // their blanking tells, see Tuning.
    double readout_fraction() const;
    // Duration of a frame relative to the one streaming started with.
    double frame_scale() const;
    // Whether AE got as close to its target as it can.
    bool converged() const { return converged_; }

  private:
    // What a frame is exposed with.
    struct Setting {
        int64_t time_ns = 0;    // when the sensor was told
        double exposure = 1.0;  // lines
        double gain = 1.0;      // over the minimum
        double digital = 1.0;
        int bracket = -1;  // see StartBracket()

        double total() const { return exposure * gain * digital; }
    };

    void UpdateExposure(const IspStats& stats, double seconds);
    void UpdateWhiteBalance(const IspStats& stats, double seconds);
    void UpdateBlackPoint(const IspStats& stats, double seconds);
    // The colour of the light as (red, blue) gains, and how sure that is, 0-1.
    std::optional<std::array<double, 3>> FindWhite(const IspStats& stats) const;
    // Tells the sensor to expose for `total_`.
    void Program(int64_t now_ns);
    void ProgramBracket(int index, int64_t now_ns);
    // Sets the sensor's gain to `factor`, or less; returns what it is.
    double SetGain(double factor, double max_gain);
    // The exposure time for `total` when frames allow for `maximum` lines.
    double ChooseExposure(double total, double minimum, double maximum) const;
    // Sets the vertical blanking for frames `scale` times as long.
    void SetFrameScale(double scale);
    double MaxGain() const;
    double MaxTotal() const;

    ControlDevice* const sensor_;
    const double target_luminance_;
    const Tuning* const tuning_;
    double compensation_ = 1.0;
    IspParams params_;
    bool ae_lock_ = false;
    bool awb_lock_ = false;
    bool awb_started_ = false;
    bool awb_moving_ = false;
    double awb_seconds_ = 0.0;  // since the last time
    bool black_started_ = false;
    bool spot_ = false;
    bool converged_ = false;

    // What to expose for: exposure lines times gains. The sensor is told with
    // the next frame.
    double total_ = 0.0;
    // Of the last streaming, in seconds instead of lines; 0 for none.
    double last_total_ = 0.0;
    std::vector<double> multiples_;
    size_t next_multiple_ = 0;
    // What they are multiples of.
    Setting bracket_base_;
    double held_back_ = 1.0;
    // Approaching the target. Not every little change is worth it.
    bool moving_ = false;
    bool started_ = false;
    int off_target_frames_ = 0;
    // Told to the sensor, oldest first, and what the current frame shows.
    std::deque<Setting> settings_;
    Setting shown_;
    // What frames showed before the oldest of these.
    std::optional<Setting> old_;
    int64_t timestamp_ns_ = 0;
    int64_t last_timestamp_ns_ = 0;

    // Sensor controls, when it has them.
    std::optional<ControlRange> exposure_range_;
    int32_t exposure_ = 0;
    // Frame length in lines: what streaming started with, and the blanking
    // that makes it up together with the height; 0 when it can not change.
    int32_t frame_height_ = 0;
    int32_t base_vblank_ = 0;
    int32_t vblank_ = 0;
    int64_t frame_ns_ = 0;
    // How long a line takes; 0 when not known.
    double line_ns_ = 0.0;
    double readout_ns_ = 0.0;
    // Exposure limit within the initial frame length.
    int32_t base_max_exposure_ = 0;
    double max_frame_scale_ = 1.0;
    uint32_t gain_id_ = 0;
    std::optional<ControlRange> gain_range_;
    int32_t gain_ = 0;
    FlickerDetector flicker_;
};

}  // namespace aidl::android::hardware::camera::mainline
