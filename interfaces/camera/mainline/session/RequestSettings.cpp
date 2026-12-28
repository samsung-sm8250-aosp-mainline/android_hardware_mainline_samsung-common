/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "session/RequestSettings.h"

#include <algorithm>
#include <cmath>

#include <system/camera_metadata.h>

#include "device/RequestTemplates.h"

namespace aidl::android::hardware::camera::mainline {

namespace {

// Zoom ratios this close to 1 are no zoom.
constexpr float kZoomEpsilon = 1e-4f;

Rect Centered(Size array, int32_t width, int32_t height) {
    return {(array.width - width) / 2, (array.height - height) / 2, width, height};
}

// The first metering region of `tag`, as fractions of the active array. Its
// coordinates are relative to the zoomed field of view, `zoom`, if the zoom
// ratio is used.
std::array<float, 4> ParseRegion(const Metadata& settings, uint32_t tag, Size array,
                                 const Rect& zoom) {
    // x0, y0, x1, y1 (exclusive), weight; weight 0 = none.
    const auto regions = settings.GetI32s(tag);
    if (regions.size() < 5 || regions[4] <= 0 || array.width <= 0 || array.height <= 0) return {};
    const auto map = [](int32_t value, int32_t size, int32_t start, int32_t length) {
        const float fraction = std::clamp(static_cast<float>(value) / size, 0.0f, 1.0f);
        return (start + fraction * length) / size;
    };
    const std::array<float, 4> region = {map(regions[0], array.width, zoom.x, zoom.width),
                                         map(regions[1], array.height, zoom.y, zoom.height),
                                         map(regions[2], array.width, zoom.x, zoom.width),
                                         map(regions[3], array.height, zoom.y, zoom.height)};
    if (region[2] <= region[0] || region[3] <= region[1]) return {};
    return region;
}

}  // namespace

RequestSettings ParseSettings(const Metadata& settings, const CameraDescription& description) {
    RequestSettings parsed;

    const auto fps = settings.GetI32s(ANDROID_CONTROL_AE_TARGET_FPS_RANGE);
    const auto& ranges = description.fps_ranges();
    if (fps.size() == 2 && std::find(ranges.begin(), ranges.end(),
                                     std::array<int32_t, 2>{fps[0], fps[1]}) != ranges.end()) {
        parsed.fps_range = {fps[0], fps[1]};
    } else {
        parsed.fps_range = DefaultFpsRange(description, /*fixed=*/false);
    }

    parsed.ae_compensation = std::clamp(
            settings.GetI32(ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION).value_or(0),
            -kMaxAeCompensation, kMaxAeCompensation);
    parsed.ae_lock = settings.GetU8(ANDROID_CONTROL_AE_LOCK) == ANDROID_CONTROL_AE_LOCK_ON;
    parsed.awb_lock = settings.GetU8(ANDROID_CONTROL_AWB_LOCK) == ANDROID_CONTROL_AWB_LOCK_ON;

    parsed.ae_mode = settings.GetU8(ANDROID_CONTROL_AE_MODE).value_or(ANDROID_CONTROL_AE_MODE_ON);
    parsed.flash_mode = settings.GetU8(ANDROID_FLASH_MODE).value_or(ANDROID_FLASH_MODE_OFF);
    parsed.precapture_trigger = settings.GetU8(ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER)
                                        .value_or(ANDROID_CONTROL_AE_PRECAPTURE_TRIGGER_IDLE);
    parsed.still_capture = settings.GetU8(ANDROID_CONTROL_CAPTURE_INTENT) ==
                           ANDROID_CONTROL_CAPTURE_INTENT_STILL_CAPTURE;
    parsed.hdr = description.has_hdr() && parsed.still_capture &&
                 settings.GetU8(ANDROID_CONTROL_MODE) == ANDROID_CONTROL_MODE_USE_SCENE_MODE &&
                 settings.GetU8(ANDROID_CONTROL_SCENE_MODE) == ANDROID_CONTROL_SCENE_MODE_HDR;

    const uint8_t default_af = description.has_focus()
                                       ? ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE
                                       : ANDROID_CONTROL_AF_MODE_OFF;
    const uint8_t requested_af = settings.GetU8(ANDROID_CONTROL_AF_MODE).value_or(default_af);
    if (!description.has_focus()) {
        parsed.af_mode = ANDROID_CONTROL_AF_MODE_OFF;
    } else {
        switch (requested_af) {
            case ANDROID_CONTROL_AF_MODE_OFF:
            case ANDROID_CONTROL_AF_MODE_AUTO:
            case ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE:
            case ANDROID_CONTROL_AF_MODE_CONTINUOUS_VIDEO:
                parsed.af_mode = requested_af;
                break;
            default:
                parsed.af_mode = default_af;
                break;
        }
    }
    parsed.af_trigger = settings.GetU8(ANDROID_CONTROL_AF_TRIGGER)
                                .value_or(ANDROID_CONTROL_AF_TRIGGER_IDLE);

    const auto pattern = settings.GetI32(ANDROID_SENSOR_TEST_PATTERN_MODE);
    parsed.black = pattern == ANDROID_SENSOR_TEST_PATTERN_MODE_SOLID_COLOR ||
                   pattern == ANDROID_SENSOR_TEST_PATTERN_MODE_BLACK;

    const Size array = description.active_array();
    const float max_zoom = description.max_zoom();
    const float zoom = std::clamp(settings.GetFloat(ANDROID_CONTROL_ZOOM_RATIO).value_or(1.0f),
                                  1.0f, max_zoom);
    const bool zoomed = zoom > 1.0f + kZoomEpsilon;
    const Rect view = zoomed ? Centered(array, static_cast<int32_t>(array.width / zoom),
                                        static_cast<int32_t>(array.height / zoom))
                             : Rect{0, 0, array.width, array.height};
    if (description.has_focus()) {
        parsed.af_region = ParseRegion(settings, ANDROID_CONTROL_AF_REGIONS, array, view);
    }
    if (description.has_metering()) {
        parsed.ae_region = ParseRegion(settings, ANDROID_CONTROL_AE_REGIONS, array, view);
    }
    if (zoomed) {
        // Zoom ratio takes over; the crop region then stays the full array.
        parsed.region = view;
        parsed.result_crop_region = {0, 0, array.width, array.height};
        parsed.result_zoom_ratio = zoom;
        return parsed;
    }

    Rect crop = {0, 0, array.width, array.height};
    const auto region = settings.GetI32s(ANDROID_SCALER_CROP_REGION);
    if (region.size() == 4 && region[2] > 0 && region[3] > 0) {
        crop = {region[0], region[1], region[2], region[3]};
    }
    // Keep it inside the array and no smaller than the maximum zoom allows.
    const int32_t min_width = static_cast<int32_t>(std::ceil(array.width / max_zoom));
    const int32_t min_height = static_cast<int32_t>(std::ceil(array.height / max_zoom));
    crop.width = std::clamp(crop.width, min_width, array.width);
    crop.height = std::clamp(crop.height, min_height, array.height);
    crop.x = std::clamp(crop.x, 0, array.width - crop.width);
    crop.y = std::clamp(crop.y, 0, array.height - crop.height);
    parsed.region = crop;
    parsed.result_crop_region = {crop.x, crop.y, crop.width, crop.height};
    parsed.result_zoom_ratio = 1.0f;
    return parsed;
}

Rect ToCaptureCoordinates(const Rect& region, Size active_array, Size capture) {
    if (active_array.width <= 0 || active_array.height <= 0)
        return {0, 0, capture.width, capture.height};
    const std::array<float, 4> part = ToCaptureFraction(
            {static_cast<float>(region.x) / active_array.width,
             static_cast<float>(region.y) / active_array.height,
             static_cast<float>(region.x + region.width) / active_array.width,
             static_cast<float>(region.y + region.height) / active_array.height},
            active_array, capture);
    const auto pixels = [](float fraction, int32_t size) {
        return static_cast<int32_t>(std::lround(fraction * size));
    };
    Rect result = {pixels(part[0], capture.width), pixels(part[1], capture.height), 0, 0};
    result.width = std::clamp(pixels(part[2], capture.width) - result.x, 2, capture.width);
    result.height = std::clamp(pixels(part[3], capture.height) - result.y, 2, capture.height);
    result.x = std::clamp(result.x, 0, capture.width - result.width);
    result.y = std::clamp(result.y, 0, capture.height - result.height);
    return result;
}

std::array<float, 4> ToCaptureFraction(const std::array<float, 4>& region, Size active_array,
                                       Size capture) {
    if (active_array.Area() <= 0 || capture.Area() <= 0) return region;
    // How much wider and taller the active array is than what the capture shows.
    const double wider = std::max(
            1.0, static_cast<double>(active_array.width) * capture.height /
                         (static_cast<double>(active_array.height) * capture.width));
    const double taller = std::max(
            1.0, static_cast<double>(active_array.height) * capture.width /
                         (static_cast<double>(active_array.width) * capture.height));
    const auto map = [](float value, double factor) {
        return static_cast<float>(std::clamp((value - 0.5) * factor + 0.5, 0.0, 1.0));
    };
    return {map(region[0], wider), map(region[1], taller), map(region[2], wider),
            map(region[3], taller)};
}

Fraction ChooseFrameInterval(const std::vector<Fraction>& intervals, int32_t max_fps) {
    if (intervals.empty()) return {1, 30};
    for (const auto& interval : intervals) {
        const int64_t ns = interval.ToNanoseconds();
        if (ns <= 0) continue;
        // Allow a little slack, e.g. 1001/30000 for 30 fps.
        if (1e9 / static_cast<double>(ns) <= max_fps + 0.5) return interval;
    }
    return intervals.back();
}

Metadata BuildResult(const Metadata& settings, const RequestSettings& parsed, int64_t timestamp_ns,
                     uint8_t pipeline_depth) {
    Metadata result = settings;
    result.Set(ANDROID_SCALER_CROP_REGION, std::vector<int32_t>(parsed.result_crop_region.begin(),
                                                                parsed.result_crop_region.end()));
    result.SetFloat(ANDROID_CONTROL_ZOOM_RATIO, parsed.result_zoom_ratio);
    result.Set(ANDROID_CONTROL_AE_TARGET_FPS_RANGE,
               std::vector<int32_t>{parsed.fps_range[0], parsed.fps_range[1]});
    result.SetI64(ANDROID_SENSOR_TIMESTAMP, timestamp_ns);
    result.SetU8(ANDROID_REQUEST_PIPELINE_DEPTH, pipeline_depth);

    result.SetI32(ANDROID_CONTROL_AE_EXPOSURE_COMPENSATION, parsed.ae_compensation);
    result.SetU8(ANDROID_CONTROL_AE_STATE, parsed.ae_lock ? ANDROID_CONTROL_AE_STATE_LOCKED
                                                          : ANDROID_CONTROL_AE_STATE_CONVERGED);
    result.SetU8(ANDROID_CONTROL_AWB_STATE, parsed.awb_lock ? ANDROID_CONTROL_AWB_STATE_LOCKED
                                                            : ANDROID_CONTROL_AWB_STATE_CONVERGED);
    result.SetU8(ANDROID_CONTROL_AF_STATE, ANDROID_CONTROL_AF_STATE_INACTIVE);
    result.SetU8(ANDROID_FLASH_STATE, ANDROID_FLASH_STATE_UNAVAILABLE);
    result.SetU8(ANDROID_LENS_STATE, ANDROID_LENS_STATE_STATIONARY);
    result.SetU8(ANDROID_STATISTICS_SCENE_FLICKER, ANDROID_STATISTICS_SCENE_FLICKER_NONE);
    return result;
}

}  // namespace aidl::android::hardware::camera::mainline
