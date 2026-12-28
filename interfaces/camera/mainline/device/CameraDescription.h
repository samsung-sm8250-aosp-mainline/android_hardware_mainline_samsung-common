/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <aidl/android/hardware/camera/device/StreamConfiguration.h>

#include "device/StreamPlanner.h"
#include "isp/BayerFormat.h"
#include "provider/Discovery.h"
#include "utils/Metadata.h"

namespace aidl::android::hardware::camera::mainline {

// Maximum number of output streams per session, by kind
// (ANDROID_REQUEST_MAX_NUM_OUTPUT_STREAMS): no RAW, two processed (YUV /
// PRIVATE) and one stalling (JPEG).
constexpr int kMaxProcessedStreams = 2;
constexpr int kMaxStallingStreams = 1;

// Frames that can be in flight in the pipeline
// (ANDROID_REQUEST_PIPELINE_MAX_DEPTH).
constexpr uint8_t kPipelineMaxDepth = 4;
// Buffers of an output stream that can be with the HAL. More than frames in
// flight, as requests would have to wait whenever a consumer is a little late.
constexpr int32_t kMaxStreamBuffers = 2 * kPipelineMaxDepth;

// Frames until the settings of a request show in the picture, for sensors
// behind the software ISP (ANDROID_SYNC_MAX_LATENCY): most take a new exposure
// two frames late. The most that BURST_CAPTURE allows.
constexpr int32_t kSyncMaxLatency = 4;

// Exposure compensation: +-3 EV in steps of 1/6 EV, fine enough for a slider.
constexpr int32_t kAeCompensationStepsPerEv = 6;
constexpr int32_t kMaxAeCompensation = 3 * kAeCompensationStepsPerEv;

// Everything about a camera that is fixed once it is discovered, shared by
// the camera device, its sessions and the request templates.
class CameraDescription {
  public:
    // `flash_levels`: torch strength levels of the camera's flash, 0 if it
    // has none.
    static std::shared_ptr<const CameraDescription> Create(const CameraCandidate& candidate,
                                                           int32_t flash_levels = 0);

    const CameraCandidate& candidate() const { return candidate_; }
    const StreamPlanner& planner() const { return planner_; }
    const Metadata& characteristics() const { return characteristics_; }

    bool internal() const { return candidate_.internal; }
    bool has_flash() const { return flash_levels_ > 0; }
    bool has_focus() const { return candidate_.has_focus; }
    // AE regions: only the software ISP's auto exposure can meter a spot.
    bool has_metering() const { return has_metering_; }
    // The full field of view: ANDROID_SENSOR_INFO_ACTIVE_ARRAY_SIZE.
    Size active_array() const { return planner_.MaxSize(); }
    float max_zoom() const { return max_zoom_; }
    // ANDROID_CONTROL_AE_AVAILABLE_TARGET_FPS_RANGES as (min, max) pairs.
    const std::vector<std::array<int32_t, 2>>& fps_ranges() const { return fps_ranges_; }
    int32_t jpeg_max_size() const { return jpeg_max_size_; }
    bool has_raw() const { return raw_mode_.has_value(); }
    Size raw_size() const { return raw_mode_.has_value() ? raw_mode_->size : Size{}; }
    // Whether pictures of the largest size come fast, and with the settings
    // asked for, as ANDROID_REQUEST_AVAILABLE_CAPABILITIES_BURST_CAPTURE needs.
    bool has_burst() const;
    // Whether still captures can be merged from several exposures.
    bool has_hdr() const {
        return candidate_.gpu_isp && candidate_.pipeline != nullptr && has_metering();
    }
    float focal_length() const { return focal_length_; }
    float aperture() const { return aperture_; }

    // Checks a stream configuration and picks the capture mode for it.
    // Returns nullopt, with the reason in `why`, if it is not supported.
    std::optional<CaptureMode> PlanStreams(const device::StreamConfiguration& config,
                                           std::string* why) const;
    // The capture mode for outputs of `sizes` at up to `fps`; nullopt to keep
    // the one PlanStreams() picked.
    std::optional<CaptureMode> Replan(const std::vector<Size>& sizes, int32_t fps) const {
        return sizes.empty() ? std::nullopt : planner_.Plan(sizes, fps);
    }

  private:
    CameraDescription(const CameraCandidate& candidate, int32_t flash_levels);
    void BuildCharacteristics();

    CameraCandidate candidate_;
    const int32_t flash_levels_;
    StreamPlanner planner_;
    std::optional<CaptureMode> raw_mode_;
    const bool has_metering_;
    float max_zoom_ = 1.0f;
    std::vector<std::array<int32_t, 2>> fps_ranges_;
    int32_t jpeg_max_size_ = 0;
    float focal_length_ = 0.0f;
    float aperture_ = 0.0f;
    Metadata characteristics_;
};

}  // namespace aidl::android::hardware::camera::mainline
