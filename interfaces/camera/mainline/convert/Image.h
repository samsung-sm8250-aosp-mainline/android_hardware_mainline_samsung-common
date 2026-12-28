/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <cstdint>
#include <memory>
#include <vector>

#include "device/StreamPlanner.h"

namespace aidl::android::hardware::camera::mainline {

struct Rect {
    int32_t x = 0;
    int32_t y = 0;
    int32_t width = 0;
    int32_t height = 0;

    bool operator==(const Rect& other) const {
        return x == other.x && y == other.y && width == other.width && height == other.height;
    }
};

// A planar YUV 4:2:0 image in memory owned by this object, or borrowed. Reused
// from frame to frame; Resize() only reallocates when growing.
class I420Image {
  public:
    // Readable bytes past the last plane: the JPEG encoder reads whole 16 pixel
    // blocks, past the end of rows whose width is no multiple of 16.
    static constexpr size_t kSlack = 64;

    void Resize(int32_t width, int32_t height);
    // Refers to an image elsewhere, and holds on to `owner`, until Release() or
    // Resize().
    void Borrow(uint8_t* y, uint8_t* u, uint8_t* v, int32_t y_stride, int32_t uv_stride, Size size,
                std::shared_ptr<const void> owner);
    // Lets go of a borrowed image.
    void Release();

    int32_t width() const { return width_; }
    int32_t height() const { return height_; }
    Size size() const { return {width_, height_}; }

    uint8_t* y() { return borrowed_.y ? borrowed_.y : data_.data(); }
    uint8_t* u() { return borrowed_.y ? borrowed_.u : data_.data() + y_size(); }
    uint8_t* v() { return borrowed_.y ? borrowed_.v : data_.data() + y_size() + uv_size(); }
    const uint8_t* y() const { return const_cast<I420Image*>(this)->y(); }
    const uint8_t* u() const { return const_cast<I420Image*>(this)->u(); }
    const uint8_t* v() const { return const_cast<I420Image*>(this)->v(); }
    int32_t y_stride() const { return borrowed_.y ? borrowed_.y_stride : width_; }
    int32_t uv_stride() const { return borrowed_.y ? borrowed_.uv_stride : (width_ + 1) / 2; }

    // Full range (JPEG) rather than video range YCbCr.
    bool full_range = false;

  private:
    size_t y_size() const { return static_cast<size_t>(width_) * height_; }
    size_t uv_size() const { return static_cast<size_t>(uv_stride()) * ((height_ + 1) / 2); }

    int32_t width_ = 0;
    int32_t height_ = 0;
    std::vector<uint8_t> data_;
    struct {
        uint8_t* y = nullptr;
        uint8_t* u = nullptr;
        uint8_t* v = nullptr;
        int32_t y_stride = 0;
        int32_t uv_stride = 0;
        std::shared_ptr<const void> owner;
    } borrowed_;
};

// Where to write a YUV 4:2:0 output: planar or semi-planar (either chroma
// order), as described by an android_ycbcr of a locked graphic buffer.
struct YuvDestination {
    uint8_t* y = nullptr;
    uint8_t* cb = nullptr;
    uint8_t* cr = nullptr;
    int32_t y_stride = 0;
    int32_t c_stride = 0;
    // 1: planar, 2: interleaved.
    int32_t c_step = 1;
};

// Where to write an RGBA 8888 output (bytes R, G, B, A in memory).
struct RgbaDestination {
    uint8_t* data = nullptr;
    int32_t stride_bytes = 0;
};

}  // namespace aidl::android::hardware::camera::mainline
