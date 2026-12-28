/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <linux/videodev2.h>

#include <gtest/gtest.h>

#include "device/StreamPlanner.h"

namespace aidl::android::hardware::camera::mainline {
namespace {

FrameSize Frame(uint32_t width, uint32_t height, std::vector<Fraction> intervals) {
    return {width, height, std::move(intervals)};
}

FormatDescription Format(uint32_t fourcc, std::vector<FrameSize> sizes, bool emulated = false) {
    FormatDescription format;
    format.fourcc = fourcc;
    format.sizes = std::move(sizes);
    format.emulated = emulated;
    return format;
}

// Unbinned 16:9 modes with more pixels than the 4:3 one that shows more.
std::vector<FormatDescription> WideSensor() {
    return {Format(V4L2_PIX_FMT_SRGGB10P,
                   {Frame(6528, 3672, {{1, 30}, {1, 15}}), Frame(3840, 2160, {{1, 30}, {1, 15}}),
                    Frame(3264, 2448, {{1, 60}, {1, 30}, {1, 15}}),
                    Frame(3264, 1836, {{1, 60}, {1, 30}, {1, 15}}),
                    Frame(1632, 1224, {{1, 120}, {1, 60}, {1, 30}, {1, 15}})})};
}

// A typical USB 2.0 webcam: YUYV is slow at high resolutions, MJPEG is not.
std::vector<FormatDescription> Webcam() {
    return {
            Format(V4L2_PIX_FMT_YUYV, {Frame(1920, 1080, {{1, 5}}), Frame(1280, 720, {{1, 10}}),
                                       Frame(640, 480, {{1, 30}, {1, 15}})}),
            Format(V4L2_PIX_FMT_MJPEG, {Frame(1920, 1080, {{1, 30}}), Frame(1280, 720, {{1, 30}}),
                                        Frame(640, 480, {{1, 30}})}),
    };
}

TEST(StreamPlannerTest, OutputSizesIncludeStandardSizes) {
    StreamPlanner planner(Webcam());
    EXPECT_EQ(planner.MaxSize(), (Size{1920, 1080}));
    EXPECT_TRUE(planner.IsOutputSize({1920, 1080}));
    EXPECT_TRUE(planner.IsOutputSize({640, 480}));
    // Standard sizes that fit.
    EXPECT_TRUE(planner.IsOutputSize({320, 240}));
    EXPECT_TRUE(planner.IsOutputSize({176, 144}));
    EXPECT_FALSE(planner.IsOutputSize({2560, 1440}));
    EXPECT_FALSE(planner.IsOutputSize({100, 100}));

    // Largest first, no duplicates.
    const auto& sizes = planner.OutputSizes();
    ASSERT_FALSE(sizes.empty());
    EXPECT_EQ(sizes.front().size, (Size{1920, 1080}));
    for (size_t i = 1; i < sizes.size(); ++i) {
        EXPECT_GE(sizes[i - 1].size.Area(), sizes[i].size.Area());
        EXPECT_NE(sizes[i - 1].size, sizes[i].size);
    }
}

TEST(StreamPlannerTest, WideSensorModes) {
    StreamPlanner planner(WideSensor());
    EXPECT_EQ(planner.MaxSize(), (Size{3264, 2448}));
    ASSERT_TRUE(planner.RawMode().has_value());
    EXPECT_EQ(planner.RawMode()->size, (Size{3264, 2448}));
    EXPECT_EQ(planner.OutputSizes().front().size, (Size{6528, 3672}));
    const auto plan = [&](const std::vector<Size>& outputs) { return planner.Plan(outputs)->size; };
    EXPECT_EQ(plan({{1440, 1080}, {3264, 2448}}), (Size{3264, 2448}));
    EXPECT_EQ(plan({{1440, 1080}, {1920, 1080}}), (Size{3264, 1836}));
    EXPECT_EQ(plan({{1280, 720}}), (Size{1632, 1224}));
    EXPECT_EQ(plan({{1280, 720}, {3840, 2160}}), (Size{3840, 2160}));
    for (const auto& output : planner.OutputSizes()) {
        const int fps = output.size.Area() > 1920 * 1080 ? 30 : 60;
        EXPECT_NEAR(1e9 / output.min_frame_duration_ns, fps, 0.1) << output.size.width;
    }
}

TEST(StreamPlannerTest, EnlargesForFrameRate) {
    StreamPlanner planner(WideSensor(), /*gpu=*/true);
    const auto plan = [&](const std::vector<Size>& outputs, int32_t fps) {
        return planner.Plan(outputs, fps)->size;
    };
    // 3264x1836 at 60 fps is enough for 2160p, but only when that is wanted.
    EXPECT_EQ(plan({{1280, 720}, {3840, 2160}}, 60), (Size{3264, 1836}));
    EXPECT_EQ(plan({{1280, 720}, {3840, 2160}}, 30), (Size{3840, 2160}));
    EXPECT_EQ(plan({{1280, 720}, {3840, 2160}}, 24), (Size{3840, 2160}));
    EXPECT_EQ(plan({{1920, 1080}}, 60), (Size{3264, 1836}));
    EXPECT_EQ(plan({{1280, 720}}, 60), (Size{1632, 1224}));
    // Too large for that.
    EXPECT_EQ(plan({{6528, 3672}}, 60), (Size{6528, 3672}));
    for (const auto& output : planner.OutputSizes()) {
        // 1632x1224 is enlarged up to 1920x1080 at 120 fps.
        const int fps = output.size.Area() > 3840 * 2160   ? 30
                        : output.size.Area() > 1920 * 1080 ? 60
                                                           : 120;
        EXPECT_NEAR(1e9 / output.min_frame_duration_ns, fps, 0.1) << output.size.width;
    }
    // The CPU does not enlarge.
    EXPECT_EQ(StreamPlanner(WideSensor()).Plan({{3840, 2160}}, 60)->size, (Size{3840, 2160}));
}

TEST(StreamPlannerTest, HighFrameRates) {
    const std::vector<FormatDescription> formats = {
            Format(V4L2_PIX_FMT_SGRBG10P,
                   {Frame(4032, 3024, {{1, 30}}), Frame(4032, 2268, {{1, 120}, {1, 60}, {1, 30}}),
                    Frame(2016, 1134, {{1, 240}, {1, 120}, {1, 60}, {1, 30}})})};
    StreamPlanner planner(formats, /*gpu=*/true);
    EXPECT_EQ(planner.FrameRates(), (std::vector<int32_t>{30, 60, 120}));
    EXPECT_EQ(planner.Plan({{1920, 1080}}, 120)->size, (Size{2016, 1134}));
    EXPECT_EQ(planner.Plan({{1920, 1080}, {3840, 2160}}, 120)->size, (Size{4032, 2268}));
    for (const auto& output : planner.OutputSizes()) {
        const int fps = output.size.Area() > 3840 * 2160 ? 30 : 120;
        EXPECT_NEAR(1e9 / output.min_frame_duration_ns, fps, 0.1) << output.size.width;
    }
    // Too much for the CPU.
    EXPECT_EQ(StreamPlanner(formats).FrameRates(), (std::vector<int32_t>{30, 60}));
}

TEST(StreamPlannerTest, EnlargesToStandardSize) {
    const std::vector<FormatDescription> formats = {
            Format(V4L2_PIX_FMT_SGRBG10P,
                   {Frame(3264, 2448, {{1, 30}, {1, 15}}), Frame(1632, 1224, {{1, 30}, {1, 15}})})};
    StreamPlanner planner(formats, /*gpu=*/true);
    EXPECT_TRUE(planner.IsOutputSize({3840, 2160}));
    EXPECT_TRUE(planner.IsEnlarged({3840, 2160}));
    EXPECT_FALSE(planner.IsEnlarged({3264, 2448}));
    EXPECT_FALSE(planner.IsEnlarged({1920, 1080}));
    EXPECT_EQ(planner.MaxSize(), (Size{3264, 2448}));
    for (const int32_t fps : {15, 24, 30}) {
        const auto mode = planner.Plan({{1632, 1224}, {3840, 2160}}, fps);
        ASSERT_TRUE(mode.has_value());
        EXPECT_EQ(mode->size, (Size{3264, 2448}));
    }
    EXPECT_EQ(planner.Plan({{1280, 720}})->size, (Size{1632, 1224}));

    // Neither on the CPU, nor from a much smaller mode.
    EXPECT_FALSE(StreamPlanner(formats).IsOutputSize({3840, 2160}));
    StreamPlanner small({Format(V4L2_PIX_FMT_SGRBG10P, {Frame(2592, 1944, {{1, 30}})})},
                        /*gpu=*/true);
    EXPECT_FALSE(small.IsOutputSize({3840, 2160}));
}

TEST(StreamPlannerTest, OutputDurationIsFastestContainingMode) {
    StreamPlanner planner(Webcam());
    for (const auto& output : planner.OutputSizes()) {
        // MJPEG gives 30 fps everywhere.
        EXPECT_EQ(output.min_frame_duration_ns, 33'333'333) << output.size.width;
    }
}

TEST(StreamPlannerTest, PlanPrefersFrameRateThenSize) {
    StreamPlanner planner(Webcam());

    // 640x480: YUYV at 30 fps, no need to decode MJPEG.
    auto mode = planner.Plan({{640, 480}});
    ASSERT_TRUE(mode.has_value());
    EXPECT_EQ(mode->fourcc, V4L2_PIX_FMT_YUYV);
    EXPECT_EQ(mode->size, (Size{640, 480}));

    // 1280x720: YUYV only does 10 fps, MJPEG 30.
    mode = planner.Plan({{1280, 720}, {320, 240}});
    ASSERT_TRUE(mode.has_value());
    EXPECT_EQ(mode->fourcc, V4L2_PIX_FMT_MJPEG);
    EXPECT_EQ(mode->size, (Size{1280, 720}));

    // A 4:3 and a 16:9 output need a mode containing both.
    mode = planner.Plan({{1280, 720}, {640, 480}});
    ASSERT_TRUE(mode.has_value());
    EXPECT_EQ(mode->size, (Size{1280, 720}));
}

TEST(StreamPlannerTest, PlanFailsWhenNothingFits) {
    StreamPlanner planner(Webcam());
    EXPECT_FALSE(planner.Plan({{2560, 1440}}).has_value());
    EXPECT_FALSE(planner.Plan({{1920, 1080}, {640, 1200}}).has_value());
}

TEST(StreamPlannerTest, PlanAvoidsEmulatedFormats) {
    StreamPlanner planner({
            Format(V4L2_PIX_FMT_RGB24, {Frame(640, 480, {{1, 30}})}, /*emulated=*/true),
            Format(V4L2_PIX_FMT_NV12, {Frame(640, 480, {{1, 30}})}),
    });
    auto mode = planner.Plan({{640, 480}});
    ASSERT_TRUE(mode.has_value());
    EXPECT_EQ(mode->fourcc, V4L2_PIX_FMT_NV12);
}

TEST(StreamPlannerTest, IgnoresUnusableFormats) {
    StreamPlanner planner({
            Format(V4L2_PIX_FMT_H264, {Frame(2592, 1944, {{1, 30}})}),
            Format(V4L2_PIX_FMT_YUYV,
                   {Frame(640, 480, {}), Frame(0, 0, {{1, 30}}), Frame(320, 240, {{1, 30}})}),
    });
    EXPECT_EQ(planner.MaxSize(), (Size{320, 240}));
    EXPECT_EQ(planner.Modes().size(), 1u);
}

TEST(StreamPlannerTest, FrameRatesCapped) {
    StreamPlanner planner({Format(V4L2_PIX_FMT_SRGGB10P,
                                  {Frame(4000, 3000, {{1, 30}}),
                                   Frame(1920, 1080, {{1, 240}, {1, 60}, {1, 30}})})});
    EXPECT_EQ(planner.FrameRates(), (std::vector<int32_t>{30, 60}));
    for (const auto& output : planner.OutputSizes()) {
        if (output.size.Area() > 1920LL * 1080) {
            EXPECT_GE(output.min_frame_duration_ns, 1'000'000'000LL / 30);
        } else {
            EXPECT_GE(output.min_frame_duration_ns, 1'000'000'000LL / 60);
        }
    }
}

TEST(StreamPlannerTest, FrameRates) {
    StreamPlanner planner(Webcam());
    EXPECT_EQ(planner.FrameRates(), (std::vector<int32_t>{5, 10, 15, 30}));

    StreamPlanner ntsc({Format(V4L2_PIX_FMT_YUYV, {
                                                          Frame(720, 480, {{1001, 30000}}),
                                                  })});
    EXPECT_EQ(ntsc.FrameRates(), (std::vector<int32_t>{30}));
}

TEST(StreamPlannerTest, Empty) {
    StreamPlanner planner({});
    EXPECT_TRUE(planner.OutputSizes().empty());
    EXPECT_FALSE(planner.Plan({{640, 480}}).has_value());
    EXPECT_TRUE(planner.FrameRates().empty());
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
