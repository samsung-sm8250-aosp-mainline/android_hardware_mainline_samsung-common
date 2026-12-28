/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "convert/Image.h"

namespace aidl::android::hardware::camera::mainline {

void I420Image::Resize(int32_t width, int32_t height) {
    Release();
    width_ = width;
    height_ = height;
    const size_t needed = y_size() + 2 * uv_size() + kSlack;
    if (data_.size() < needed) data_.resize(needed);
}

void I420Image::Borrow(uint8_t* y, uint8_t* u, uint8_t* v, int32_t y_stride, int32_t uv_stride,
                       Size size, std::shared_ptr<const void> owner) {
    borrowed_ = {y, u, v, y_stride, uv_stride, std::move(owner)};
    width_ = size.width;
    height_ = size.height;
}

void I420Image::Release() {
    if (borrowed_.y == nullptr) return;
    borrowed_ = {};
    width_ = 0;
    height_ = 0;
}

}  // namespace aidl::android::hardware::camera::mainline
