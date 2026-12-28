/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <cmath>
#include <string>

#include <gtest/gtest.h>

#include "isp/Tuning.h"

namespace aidl::android::hardware::camera::mainline {
namespace {

std::string Lens(const std::string& color, const std::string& zone, const std::string& gain) {
    std::string line = "lens " + color + " " + zone;
    for (int i = 0; i < Rendering::kLensPoints; ++i) line += " " + (i == 0 ? gain : "1");
    return line + "\n";
}

TEST(TuningTest, NeutralWithoutValues) {
    const auto tuning = Tuning::Parse("# nothing\n\n");
    ASSERT_NE(tuning, nullptr);
    EXPECT_FALSE(tuning->has_ccm());
    EXPECT_DOUBLE_EQ(tuning->BlackLevel(4.0, 64.0), 64.0);
    const Rendering look = tuning->Render(1.5, 1.5, 1.0, 1.0);
    for (int i = 0; i < 9; ++i) EXPECT_DOUBLE_EQ(look.ccm[i], i % 4 == 0 ? 1.0 : 0.0);
    for (const auto& point : look.lens) {
        for (const float gain : point) EXPECT_FLOAT_EQ(gain, 1.0f);
    }
    // The sRGB gamma.
    EXPECT_DOUBLE_EQ(ToneCurve(look.tone, 0.0), 0.0);
    EXPECT_NEAR(ToneCurve(look.tone, 1.0), 1.0, 0.001);
    EXPECT_NEAR(ToneCurve(look.tone, 0.25), 0.537, 0.001);
    EXPECT_NEAR(ToneCurve(look.tone, 0.01), 0.0998, 0.001);
}

TEST(TuningTest, MissingFile) {
    EXPECT_EQ(Tuning::Load("/nonexistent"), nullptr);
}

TEST(TuningTest, BlackLevel) {
    const auto tuning = Tuning::Parse("black 1 64\nblack 4 66\nblack 16 62\n");
    ASSERT_NE(tuning, nullptr);
    EXPECT_DOUBLE_EQ(tuning->BlackLevel(1.0, 0.0), 64.0);
    EXPECT_DOUBLE_EQ(tuning->BlackLevel(2.0, 0.0), 65.0);
    EXPECT_DOUBLE_EQ(tuning->BlackLevel(4.0, 0.0), 66.0);
    EXPECT_DOUBLE_EQ(tuning->BlackLevel(8.0, 0.0), 64.0);
    EXPECT_DOUBLE_EQ(tuning->BlackLevel(64.0, 0.0), 62.0);
}

TEST(TuningTest, MatricesByLightAndGain) {
    const auto tuning = Tuning::Parse(
            "matrix 1000 3000 2 -1 0 0 1 0 0 0 1\n"
            "matrix 6500 10000 1 0 0 0 1 0 0 -1 2\n"
            "matrix_dark 1 0 0 0 1 0 0 0 1\n");
    ASSERT_NE(tuning, nullptr);
    EXPECT_TRUE(tuning->has_ccm());
    // Little red gain: the light is red.
    EXPECT_DOUBLE_EQ(tuning->Render(1.0, 3.0, 1.0, 1.0).ccm[0], 2.0);
    EXPECT_DOUBLE_EQ(tuning->Render(2.0, 1.0, 1.0, 1.0).ccm[0], 1.0);
    EXPECT_DOUBLE_EQ(tuning->Render(2.0, 1.0, 1.0, 1.0).ccm[8], 2.0);
    const double between = tuning->Render(1.0, 1.0, 1.0, 1.0).ccm[0];
    EXPECT_GT(between, 1.1);
    EXPECT_LT(between, 1.9);
    // In the dark, the other one takes over.
    EXPECT_NEAR(tuning->Render(1.0, 3.0, 8.0, 12.0).ccm[0], 1.5, 1e-9);
    EXPECT_NEAR(tuning->Render(1.0, 3.0, 8.0, 32.0).ccm[0], 1.0, 1e-9);
}

TEST(TuningTest, Lens) {
    std::string text;
    for (const char* color : {"red", "green", "blue"}) text += Lens(color, "2000 9000", "4");
    const auto tuning = Tuning::Parse(text + "lens_dark 0.5\n");
    ASSERT_NE(tuning, nullptr);
    EXPECT_FLOAT_EQ(tuning->Render(1.5, 1.5, 1.0, 1.0).lens[0][1], 4.0f);
    EXPECT_FLOAT_EQ(tuning->Render(1.5, 1.5, 1.0, 1.0).lens[1][1], 1.0f);
    EXPECT_NEAR(tuning->Render(1.5, 1.5, 16.0, 16.0).lens[0][2], 2.0f, 1e-5);
}

TEST(TuningTest, Noise) {
    const auto tuning = Tuning::Parse("noise 0.1 0.02 0.3 4000\n");
    ASSERT_NE(tuning, nullptr);
    const Rendering bright = tuning->Render(1.5, 1.5, 1.0, 1.0);
    const Rendering dark = tuning->Render(1.5, 1.5, 10.0, 20.0);
    EXPECT_DOUBLE_EQ(bright.noise_shot, 0.1);
    EXPECT_DOUBLE_EQ(bright.noise_read, 0.32);
    EXPECT_DOUBLE_EQ(dark.noise_shot, 1.0);
    EXPECT_DOUBLE_EQ(dark.noise_read, 2.3);
    // Half of the width: four pixels in one.
    const Rendering binned = tuning->Render(1.5, 1.5, 10.0, 20.0, 2000);
    EXPECT_DOUBLE_EQ(binned.noise_shot, 0.25);
    EXPECT_DOUBLE_EQ(binned.noise_read, 0.8);
    EXPECT_GT(dark.max_frames, bright.max_frames);
    EXPECT_GT(dark.smoothing, bright.smoothing);
    EXPECT_LT(dark.sharpen, bright.sharpen);
}

TEST(TuningTest, White) {
    EXPECT_FALSE(Tuning::Parse("")->has_white());
    const auto tuning =
            Tuning::Parse("white 10000 0.4 0.8\nwhite 5000 0.5 0.6\nwhite 2500 0.9 0.3\n");
    ASSERT_NE(tuning, nullptr);
    ASSERT_TRUE(tuning->has_white());
    EXPECT_NEAR(std::exp(tuning->Light(5000.0)[0]), 0.5, 1e-9);
    EXPECT_NEAR(std::exp(tuning->Light(20000.0)[1]), 0.8, 1e-9);
    auto match = tuning->NearestLight(std::log(0.5), std::log(0.6));
    EXPECT_NEAR(match.temperature, 5000.0, 1.0);
    EXPECT_NEAR(match.green, 0.0, 1e-9);
    // Less of red and blue than any light.
    match = tuning->NearestLight(std::log(0.4), std::log(0.48));
    EXPECT_GT(match.green, 0.1);
    match = tuning->NearestLight(std::log(0.65), std::log(0.75));
    EXPECT_LT(match.green, -0.1);
    // The tint stays.
    const auto limited = tuning->Limit(std::log(0.9), std::log(0.27), 5000.0, 10000.0);
    EXPECT_NEAR(limited[0], std::log(0.5), 0.05);
    EXPECT_LT(limited[1], std::log(0.6) - 0.05);
}

TEST(TuningTest, Readout) {
    const auto tuning =
            Tuning::Parse("readout 3024 30 27\nreadout 2268 30 21\nreadout 2268 60 9\n");
    ASSERT_NE(tuning, nullptr);
    EXPECT_DOUBLE_EQ(tuning->ReadoutMs(3024, 30.0), 27.0);
    EXPECT_DOUBLE_EQ(tuning->ReadoutMs(2268, 24.0), 21.0);
    EXPECT_DOUBLE_EQ(tuning->ReadoutMs(2268, 60.02), 9.0);
    EXPECT_DOUBLE_EQ(tuning->ReadoutMs(2268, 120.0), 0.0);
    EXPECT_DOUBLE_EQ(tuning->ReadoutMs(1134, 30.0), 0.0);
}

TEST(TuningTest, Saturation) {
    const auto tuning = Tuning::Parse("saturation 1.5\n");
    ASSERT_NE(tuning, nullptr);
    const auto ccm = tuning->Render(1.5, 1.5, 1.0, 1.0).ccm;
    // Grey stays grey, and the brightness of colours the same.
    for (int row = 0; row < 3; ++row) {
        EXPECT_NEAR(ccm[3 * row] + ccm[3 * row + 1] + ccm[3 * row + 2], 1.0, 1e-9);
    }
    EXPECT_NEAR(0.2126 * ccm[0] + 0.7152 * ccm[3] + 0.0722 * ccm[6], 0.2126, 1e-9);
    EXPECT_NEAR(ccm[0] - ccm[3], 1.5, 1e-9);
    // Not of noise.
    EXPECT_NEAR(tuning->Render(1.5, 1.5, 16.0, 64.0).ccm[0], 1.0, 1e-9);
}

TEST(TuningTest, Depth) {
    const auto tuning = Tuning::Parse("depth 0.05\n");
    ASSERT_NE(tuning, nullptr);
    // More in linear light than what it looks like.
    EXPECT_NEAR(tuning->Render(1.5, 1.5, 1.0, 1.0).depth, 0.107, 0.001);
    // Noise has colours as well.
    EXPECT_FLOAT_EQ(tuning->Render(1.5, 1.5, 16.0, 64.0).depth, 0.0f);
}

TEST(TuningTest, RejectsBadFiles) {
    for (const std::string& text : {
                 std::string("whatever 1\n"),
                 std::string("black 1\n"),
                 std::string("black 1 x\n"),
                 std::string("noise 0.1 -1 0 4000\n"),
                 // Rows that do not sum to 1, not enough numbers, zones that overlap.
                 std::string("matrix 1000 2000 2 0 0 0 1 0 0 0 1\n"),
                 std::string("matrix 1000 2000 1 0 0 0 1 0 0 0\n"),
                 std::string("matrix 1000 3000 1 0 0 0 1 0 0 0 1\n"
                             "matrix 2000 4000 1 0 0 0 1 0 0 0 1\n"),
                 // Not enough numbers, too bright, falling, and a pole.
                 std::string("tone 1 0 0\n"),
                 std::string("tone 1.5 0 0 0 0 0 0\n"),
                 std::string("tone 3 -2 0 0 0 0 0\n"),
                 std::string("tone -1 0 0 0 -2 0 0\n"),
                 // Not from cold to warm, no colour.
                 std::string("white 3000 0.8 0.4\nwhite 5000 0.5 0.6\n"),
                 std::string("white 3000 0 0.4\n"),
                 // Longer than the frame.
                 std::string("readout 3024 30 40\n"),
                 std::string("saturation 9\n"),
                 std::string("depth 0.9\n"),
                 // Not all colours, an unknown one, and an absurd gain.
                 Lens("red", "2000 9000", "2"),
                 Lens("pink", "2000 9000", "2"),
                 Lens("red", "2000 9000", "99") + Lens("green", "2000 9000", "2") +
                         Lens("blue", "2000 9000", "2"),
         }) {
        EXPECT_EQ(Tuning::Parse(text), nullptr) << text;
    }
    const auto tuning = Tuning::Parse("tone 0 1 0 0 0 0 0\n");
    ASSERT_NE(tuning, nullptr);
    EXPECT_DOUBLE_EQ(ToneCurve(tuning->Render(1.5, 1.5, 1.0, 1.0).tone, 0.3), 0.3);
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
