/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_GpuClock"

#include "isp/GpuClock.h"

#include <android-base/file.h>
#include <android-base/logging.h>
#include <android-base/strings.h>

namespace aidl::android::hardware::camera::mainline {

using ::android::base::ReadFileToString;
using ::android::base::Trim;
using ::android::base::WriteStringToFile;

void GpuClock::Raise() {
    if (directory_.empty() || raised_) return;
    std::string highest;
    if (!ReadFileToString(directory_ + "/max_freq", &highest) ||
        !WriteStringToFile(Trim(highest), directory_ + "/min_freq")) {
        PLOG(WARNING) << directory_ << ": can not raise the clock";
        return;
    }
    raised_ = true;
}

void GpuClock::Restore() {
    if (!raised_) return;
    raised_ = false;
    // The lowest there is. Not what was there before, as that is the highest
    // one when the service died while it was raised.
    if (!WriteStringToFile("0", directory_ + "/min_freq")) {
        PLOG(WARNING) << directory_ << ": can not restore the clock";
    }
}

}  // namespace aidl::android::hardware::camera::mainline
