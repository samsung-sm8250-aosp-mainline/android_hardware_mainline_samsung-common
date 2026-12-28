/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <android-base/file.h>
#include <gtest/gtest.h>

#include "isp/GpuClock.h"

namespace aidl::android::hardware::camera::mainline {
namespace {

using ::android::base::ReadFileToString;
using ::android::base::WriteStringToFile;

TEST(GpuClockTest, RaiseAndRestore) {
    TemporaryDir directory;
    const std::string path = directory.path;
    ASSERT_TRUE(WriteStringToFile("680000000\n", path + "/max_freq"));
    ASSERT_TRUE(WriteStringToFile("220000000\n", path + "/min_freq"));
    const auto lowest = [&] {
        std::string value;
        ReadFileToString(path + "/min_freq", &value);
        return value;
    };
    {
        GpuClock clock(path);
        clock.Restore();
        EXPECT_EQ(lowest(), "220000000\n");
        clock.Raise();
        EXPECT_EQ(lowest(), "680000000");
        clock.Restore();
        EXPECT_EQ(lowest(), "0");
        clock.Raise();
    }
    EXPECT_EQ(lowest(), "0");
}

TEST(GpuClockTest, Unavailable) {
    TemporaryDir directory;
    GpuClock missing(std::string(directory.path) + "/missing");
    missing.Raise();
    GpuClock none("");
    none.Raise();
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
