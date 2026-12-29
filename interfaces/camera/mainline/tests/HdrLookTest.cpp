/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <cmath>
#include <functional>

#include <gtest/gtest.h>

#include "isp/HdrLook.h"

namespace aidl::android::hardware::camera::mainline {
namespace {

HdrLight Light(int width, int height, const std::function<double(int, int)>& value) {
    HdrLight light = {.size = {width, height}, .values = {}};
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) light.values.push_back(static_cast<float>(value(x, y)));
    }
    return light;
}

double Brightness(int step) {
    return std::exp2(HdrLook::kFirst + step / HdrLook::kStepsPerStop);
}

TEST(HdrLookTest, ChangesNothingWithoutMoreRange) {
    const HdrLook look = MakeHdrLook(
            Light(64, 48, [](int x, int y) { return 0.01 + 0.9 * x / 64 * (y + 1) / 48; }), 1.0);
    ASSERT_EQ(look.around.size(), 64u * 48);
    for (int i = 0; i < HdrLook::kSteps && Brightness(i) <= 1.0; ++i) {
        EXPECT_NEAR(look.gain[i], 0.0, 0.01) << Brightness(i);
    }
}

TEST(HdrLookTest, MakesHighlightsFit) {
    // A window eight times as bright as what an ordinary image shows.
    const auto light = Light(64, 48, [](int x, int) { return x < 40 ? 0.1 : 8.0; });
    const HdrLook look = MakeHdrLook(light, 1.0);
    double last = 0.0;
    for (int i = 0; i < HdrLook::kSteps && Brightness(i) <= 8.0; ++i) {
        const double shown = Brightness(i) * std::exp2(look.gain[i]);
        // Brighter stays brighter.
        EXPECT_GT(shown, last * 1.002) << Brightness(i);
        EXPECT_LE(shown, 1.0) << Brightness(i);
        last = shown;
    }
    EXPECT_GT(last, 0.8);
    // The rest stays about as bright as it was, or gets a little brighter next to so much
    // light. The darkest parts get less of that, or there would be fog instead of black.
    const float middle = look.gain[static_cast<int>((std::log2(0.2) - HdrLook::kFirst) *
                                                    HdrLook::kStepsPerStop)];
    EXPECT_GT(middle, -0.3);
    EXPECT_LT(middle, 1.0);
    EXPECT_LT(look.gain[8], middle);
}

TEST(HdrLookTest, GivesTheSkyItsShare) {
    // Clouds from 4 to 8, behind a wall. Next to nothing is in between.
    const auto light = Light(96, 64, [](int x, int y) {
        return x < 60 ? 0.1 : 6.0 + 2.0 * std::sin(x * 0.2) * std::cos(y * 0.2);
    });
    const HdrLook look = MakeHdrLook(light, 1.0);
    const auto stops = [&](double from, double to) {
        const auto shown = [&](double value) {
            const double step = (std::log2(value) - HdrLook::kFirst) * HdrLook::kStepsPerStop;
            return std::log2(value) + look.gain[static_cast<int>(std::lround(step))];
        };
        return shown(to) - shown(from);
    };
    EXPECT_GT(stops(4.0, 8.0), 0.4);
    EXPECT_GT(stops(4.0, 8.0), 1.5 * stops(1.0, 2.0));
}

TEST(HdrLookTest, TakesTheSideOfAnEdge) {
    const auto light = Light(96, 64, [](int x, int) { return x < 48 ? 0.05 : 6.0; });
    const HdrLook look = MakeHdrLook(light, 1.0);
    ASSERT_EQ(look.around.size(), light.values.size());
    for (const int x : {2, 40, 46, 49, 55, 93}) {
        const size_t i = 32 * 96 + x;
        const double value = std::log2(light.values[i]);
        EXPECT_NEAR(look.around[i][0] * value + look.around[i][1], value, 0.35) << x;
    }
}

TEST(HdrLookTest, DarkensNarrowStrips) {
    // As much as a wide one, about.
    const auto light =
            Light(96, 64, [](int x, int) { return (x >= 20 && x < 23) || x >= 60 ? 4.0 : 0.1; });
    const HdrLook look = MakeHdrLook(light, 1.0);
    const auto around = [&](int x) {
        return look.around[32 * 96 + x][0] * 2.0 + look.around[32 * 96 + x][1];
    };
    EXPECT_NEAR(around(21), around(80), 0.6);
}

TEST(HdrLookTest, KeepsDetails) {
    // What differs by less than an edge is of the same surroundings.
    const auto light =
            Light(96, 64, [](int x, int y) { return ((x / 2 + y / 2) & 1) != 0 ? 0.20 : 0.24; });
    const HdrLook look = MakeHdrLook(light, 1.0);
    const size_t i = 32 * 96 + 48;
    const double dark = look.around[i][0] * std::log2(0.20) + look.around[i][1];
    const double bright = look.around[i][0] * std::log2(0.24) + look.around[i][1];
    EXPECT_LT(bright - dark, 0.05);
}

TEST(HdrLookTest, BadValues) {
    EXPECT_TRUE(MakeHdrLook({}, 1.0).around.empty());
    const auto light = Light(16, 16, [](int x, int) { return x == 3 ? std::nan("") : 0.0; });
    const HdrLook look = MakeHdrLook(light, 1.5);
    for (const float gain : look.gain) EXPECT_TRUE(std::isfinite(gain));
    for (const auto& around : look.around) {
        EXPECT_TRUE(std::isfinite(around[0]) && std::isfinite(around[1]));
    }
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
