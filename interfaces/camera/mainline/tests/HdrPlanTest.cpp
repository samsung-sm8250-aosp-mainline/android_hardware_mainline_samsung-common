/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "session/HdrPlan.h"

#include <algorithm>
#include <vector>

#include <gtest/gtest.h>

namespace aidl::android::hardware::camera::mainline {
namespace {

using Use = HdrPlan::Use;

struct Result {
    int merged = 0;
    int frames = 0;
    // Exposure of the reference, 0 for an ordinary frame.
    double reference = 0.0;
    std::vector<double> exposures;
};

// Two ordinary frames come first. Those with an index in `lost` never do.
Result Simulate(HdrPlan plan, double brightest, const std::vector<int>& lost = {}) {
    Result result;
    int index = -2;
    while (!plan.done() && result.frames < 40) {
        const int now = index++;
        if (std::find(lost.begin(), lost.end(), now) != lost.end()) continue;
        const bool planned = now >= 0 && now < static_cast<int>(plan.exposures().size());
        const double exposure = planned ? plan.exposures()[now] : 1.0;
        ++result.frames;
        const Use use = plan.Next(planned ? now : -1, [&] { return brightest; });
        if (use == Use::kReference) {
            EXPECT_EQ(result.reference, 0.0);
            EXPECT_EQ(result.merged, 0);
            result.reference = exposure;
        }
        if (use == Use::kSkip) continue;
        ++result.merged;
        result.exposures.push_back(exposure);
    }
    EXPECT_TRUE(plan.done());
    return result;
}

TEST(HdrPlanTest, BrightSky) {
    const Result result = Simulate(HdrPlan(0.1, 1.0, 1.0), 12.0);
    EXPECT_EQ(result.merged, 8);
    EXPECT_EQ(result.reference, 1.0 / 16);
    // Some for the sky, and some for the shadows.
    const auto& all = result.exposures;
    EXPECT_GE(std::count_if(all.begin(), all.end(), [](double e) { return e < 0.1; }), 3);
    EXPECT_GE(std::count_if(all.begin(), all.end(), [](double e) { return e > 1.0; }), 3);
}

TEST(HdrPlanTest, WindowOfARoom) {
    // Not as short, for less noise.
    const Result result = Simulate(HdrPlan(0.1, 1.0, 1.0), 2.5);
    EXPECT_EQ(result.merged, 8);
    EXPECT_EQ(result.reference, 1.0 / 4);
    for (const double exposure : result.exposures) EXPECT_GE(exposure, 1.0 / 4);
}

TEST(HdrPlanTest, InBetween) {
    const Result result = Simulate(HdrPlan(0.1, 1.0, 1.0), 5.0);
    EXPECT_EQ(result.merged, 8);
    EXPECT_EQ(result.reference, 1.0 / 8);
}

TEST(HdrPlanTest, NothingTooBright) {
    // An ordinary frame is the reference, and none is shorter.
    const Result result = Simulate(HdrPlan(0.0, 1.0, 1.0), 1.0);
    EXPECT_EQ(result.merged, 8);
    EXPECT_EQ(result.reference, 0.0);
    for (const double exposure : result.exposures) EXPECT_GE(exposure, 1.0);
}

TEST(HdrPlanTest, TooBrightForTheImage) {
    // The sensor shows all of the light, but the image is brighter than that.
    const Result result = Simulate(HdrPlan(0.0, 8.0, 1.5), 0.9);
    EXPECT_EQ(result.reference, 1.0);
    for (const double exposure : result.exposures) EXPECT_GE(exposure, 1.0);
    EXPECT_EQ(Simulate(HdrPlan(0.0, 8.0, 1.5), 0.5).reference, 0.0);
}

TEST(HdrPlanTest, MoreFramesInTheDark) {
    EXPECT_EQ(Simulate(HdrPlan(0.1, 64.0, 1.0), 12.0).merged, 10);
    EXPECT_GT(Simulate(HdrPlan(0.0, 64.0, 1.0), 1.0).merged,
              Simulate(HdrPlan(0.0, 1.0, 1.0), 1.0).merged);
}

TEST(HdrPlanTest, LostFrames) {
    for (int lost = 0; lost < 8; ++lost) {
        const Result result = Simulate(HdrPlan(0.1, 1.0, 1.0), 12.0, {lost});
        // Without the shortest, the next one is.
        EXPECT_EQ(result.reference, lost == 0 ? 1.0 / 8 : 1.0 / 16) << lost;
        EXPECT_GE(result.merged, 6) << lost;
        EXPECT_LE(result.frames, 12) << lost;
    }
    // Without any of them, it asks for them once more, and only once.
    EXPECT_EQ(Simulate(HdrPlan(0.1, 1.0, 1.0), 12.0, {0, 1, 2}).reference, 1.0 / 16);
    const Result none = Simulate(HdrPlan(0.1, 1.0, 1.0), 12.0, {0, 1, 2, 4, 5, 6});
    EXPECT_EQ(none.reference, 0.0);
    EXPECT_LE(none.frames, 12);
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
