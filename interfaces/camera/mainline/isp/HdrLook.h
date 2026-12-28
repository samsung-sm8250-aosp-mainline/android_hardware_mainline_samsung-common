/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <vector>

#include "convert/Image.h"

namespace aidl::android::hardware::camera::mainline {

// How bright the parts of an HDR image are, in linear light: 1 is the most that an
// ordinary image shows.
struct HdrLight {
    Size size;
    std::vector<float> values;
};

// How to show an HDR image on a screen that can not: by how much to brighten or
// darken every spot. That depends on the brightness around it rather than on its
// own, so that details keep their contrast.
struct HdrLook {
    // Must match shaders/common.glsl.
    static constexpr int kSteps = 64;
    static constexpr double kFirst = -11.0;
    static constexpr double kStepsPerStop = 4.0;

    // The binary logarithm of the factor, for that of the brightness around: from
    // kFirst, in 1 / kStepsPerStop.
    std::array<float, kSteps> gain = {};
    // What is around a spot of the brightness 2^x: 2^([0] * x + [1]). Close to an
    // edge that is the side which the spot is on, or there would be halos.
    Size size;
    std::vector<std::array<float, 2>> around;
};

// `exposure` is how much brighter than the reference the image should get. Without
// anything too bright for an ordinary image, it is all that changes.
HdrLook MakeHdrLook(const HdrLight& light, double exposure);

}  // namespace aidl::android::hardware::camera::mainline
