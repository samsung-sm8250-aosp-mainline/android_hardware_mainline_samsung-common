/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <linux/videodev2.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <system/camera_metadata.h>

#include "convert/Image.h"
#include "session/FocusControl.h"

namespace aidl::android::hardware::camera::mainline {
namespace {

class FakeLensControl : public ControlDevice {
  public:
    explicit FakeLensControl(ControlRange range) : range_(range), pos_(range.default_value) {}

    bool HasControl(uint32_t id) override { return id == V4L2_CID_FOCUS_ABSOLUTE; }
    std::optional<int32_t> GetControl(uint32_t id) override {
        if (id != V4L2_CID_FOCUS_ABSOLUTE) return std::nullopt;
        return pos_;
    }
    bool SetControl(uint32_t id, int32_t value) override {
        if (id != V4L2_CID_FOCUS_ABSOLUTE) return false;
        pos_ = std::clamp(value, range_.minimum, range_.maximum);
        return true;
    }
    std::optional<ControlRange> GetControlRange(uint32_t id) override {
        if (id != V4L2_CID_FOCUS_ABSOLUTE) return std::nullopt;
        return range_;
    }

    int32_t pos() const { return pos_; }

  private:
    ControlRange range_;
    int32_t pos_;
};

RequestSettings AfSettings(uint8_t mode, uint8_t trigger = ANDROID_CONTROL_AF_TRIGGER_IDLE) {
    RequestSettings s;
    s.af_mode = mode;
    s.af_trigger = trigger;
    return s;
}

TEST(FocusControlTest, NoLensStaysInactive) {
    FocusControl af(nullptr);
    af.Start();
    af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
    af.Update(50.0);
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_INACTIVE);
    EXPECT_EQ(af.lens_state(), ANDROID_LENS_STATE_STATIONARY);
}

TEST(FocusControlTest, ConvergesToSharpnessPeak) {
    FakeLensControl lens({0, 4095, 1, 0});
    FocusControl af(&lens);
    af.Start();

    constexpr int32_t kTrueFocus = 1850;
    auto sharpness_at = [](int32_t pos, int32_t peak) {
        const double dist = static_cast<double>(pos - peak) / 250.0;
        return 1.0 + 40.0 * std::exp(-dist * dist);
    };

    for (int frame = 0; frame < 200; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(sharpness_at(lens.pos(), kTrueFocus));
        if (af.af_state() == ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED) break;
    }

    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED);
    EXPECT_EQ(af.lens_state(), ANDROID_LENS_STATE_STATIONARY);
    EXPECT_LE(std::abs(lens.pos() - kTrueFocus), 120);

    // A sudden drop in sharpness should trigger a re-scan toward a new peak.
    constexpr int32_t kNewFocus = 900;
    for (int frame = 0; frame < FocusControl::kRescanCooldownFrames + 200; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(sharpness_at(lens.pos(), kNewFocus));
    }
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED);
    EXPECT_LE(std::abs(lens.pos() - kNewFocus), 120);
}

TEST(FocusControlTest, AutoTriggerAndCancel) {
    FakeLensControl lens({0, 1000, 1, 0});
    FocusControl af(&lens);
    af.Start();

    af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_AUTO));
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_INACTIVE);

    af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_AUTO, ANDROID_CONTROL_AF_TRIGGER_START));
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN);
    EXPECT_EQ(af.lens_state(), ANDROID_LENS_STATE_MOVING);

    for (int frame = 0; frame < 200; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_AUTO));
        const double dist = static_cast<double>(lens.pos() - 620) / 100.0;
        af.Update(1.0 + 20.0 * std::exp(-dist * dist));
        if (af.af_state() == ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED) break;
    }
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED);
    EXPECT_LE(std::abs(lens.pos() - 620), 60);

    af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_AUTO, ANDROID_CONTROL_AF_TRIGGER_CANCEL));
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_INACTIVE);
}


// How sharp a scene is that is in focus at `peak`.
double SharpnessAt(int32_t position, int32_t peak) {
    const double distance = (position - peak) / 15.0;
    return 1.0 + 20.0 * std::exp(-distance * distance);
}

TEST(FocusControlTest, TapScansOnce) {
    FakeLensControl lens({205, 323, 1, 205});
    FocusControl af(&lens);
    af.Start();
    for (int frame = 0; frame < 200; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(SharpnessAt(lens.pos(), 230));
    }
    ASSERT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED);
    ASSERT_NEAR(lens.pos(), 230, 5);

    // The region arrives first, then the trigger.
    RequestSettings tap = AfSettings(ANDROID_CONTROL_AF_MODE_AUTO);
    tap.af_region = {0.1f, 0.1f, 0.2f, 0.2f};
    af.Prepare(tap);
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_INACTIVE);
    tap.af_trigger = ANDROID_CONTROL_AF_TRIGGER_START;
    af.Prepare(tap);
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN);
    int frames = 0;
    for (; frames < 200 && af.af_state() == ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN; ++frames) {
        // A repeated trigger does not start over.
        tap.af_trigger =
                frames == 5 ? ANDROID_CONTROL_AF_TRIGGER_START : ANDROID_CONTROL_AF_TRIGGER_IDLE;
        af.Prepare(tap);
        af.Update(SharpnessAt(lens.pos(), 290));
    }
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_FOCUSED_LOCKED);
    EXPECT_NEAR(lens.pos(), 290, 5);
    EXPECT_LT(frames, 20);

    // Back to continuous AF: stays, as the scene did not change.
    const int32_t position = lens.pos();
    for (int frame = 0; frame < 200; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(SharpnessAt(lens.pos(), 290) / 3);
        ASSERT_EQ(lens.pos(), position);
    }
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED);
}

TEST(FocusControlTest, LooksAgainOnceExposureSettled) {
    FakeLensControl lens({205, 323, 1, 205});
    FocusControl af(&lens);
    af.Start();
    // Too dark to see anything at first.
    for (int frame = 0; frame < 30; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(1.0, 0, /*exposure_settled=*/false);
    }
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED);
    for (int frame = 0; frame < 120; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(SharpnessAt(lens.pos(), 290));
    }
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED);
    EXPECT_NEAR(lens.pos(), 290, 5);
}

TEST(FocusControlTest, WaitsForExposure) {
    FakeLensControl lens({205, 323, 1, 260});
    FocusControl af(&lens);
    af.Start();
    af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_SCAN);
    for (int frame = 0; frame < 5; ++frame) af.Update(1.0, 0, /*exposure_settled=*/false);
    EXPECT_EQ(lens.pos(), 260);
    af.Update(1.0, 0, /*exposure_settled=*/true);
    EXPECT_NE(lens.pos(), 260);

    // But not forever, and not when it was asked for.
    FakeLensControl other_lens({205, 323, 1, 260});
    FocusControl other(&other_lens);
    other.Start();
    other.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
    for (int frame = 0; frame < FocusControl::kMaxExposureFrames; ++frame) {
        EXPECT_EQ(other_lens.pos(), 260);
        other.Update(1.0, 0, /*exposure_settled=*/false);
    }
    EXPECT_NE(other_lens.pos(), 260);
    FakeLensControl third_lens({205, 323, 1, 260});
    FocusControl third(&third_lens);
    third.Start();
    third.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_AUTO, ANDROID_CONTROL_AF_TRIGGER_START));
    EXPECT_NE(third_lens.pos(), 260);
}

TEST(FocusControlTest, Window) {
    FakeLensControl lens({205, 323, 1, 205});
    FocusControl af(&lens);
    af.Start();
    using Window = std::array<float, 4>;
    const auto expect = [&](const Window& expected) {
        const Window window = af.window();
        for (int i = 0; i < 4; ++i) EXPECT_NEAR(window[i], expected[i], 1e-5) << i;
    };
    RequestSettings settings = AfSettings(ANDROID_CONTROL_AF_MODE_AUTO);
    af.Prepare(settings);
    expect({0.25f, 0.25f, 0.75f, 0.75f});
    // The central half of the field of view is visible.
    af.SetView({0.25f, 0.25f, 0.75f, 0.75f});
    expect({0.375f, 0.375f, 0.625f, 0.625f});
    settings.af_region = {0.3f, 0.4f, 0.45f, 0.5f};
    af.Prepare(settings);
    expect({0.3f, 0.4f, 0.45f, 0.5f});
    // Partly out of view, and too small.
    settings.af_region = {0.1f, 0.5f, 0.45f, 0.5001f};
    af.Prepare(settings);
    expect({0.25f, 0.48005f, 0.45f, 0.52005f});
    settings.af_region = {0.0f, 0.0f, 0.2f, 0.2f};
    af.Prepare(settings);
    expect({0.375f, 0.375f, 0.625f, 0.625f});
}

TEST(FocusControlTest, FlatSceneDoesNotLock) {
    FakeLensControl lens({205, 323, 1, 205});
    FocusControl af(&lens);
    af.Start();
    for (int frame = 0; frame < 200; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(1.0);
        if (af.af_state() == ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED) break;
    }
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED);
}

TEST(FocusControlTest, WeakEdgePeakDoesNotLock) {
    FakeLensControl lens({205, 323, 1, 205});
    FocusControl af(&lens);
    af.Start();
    for (int frame = 0; frame < 200; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        // Sharpness rising only 30% towards the far end stop.
        af.Update(1.0 + 0.3 * (lens.pos() - 205) / 118.0);
        if (af.af_state() == ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED) break;
    }
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED);
    EXPECT_EQ(lens.pos(), 323);
}

TEST(FocusControlTest, PeakNextToEdgeNeedsMoreContrast) {
    FakeLensControl lens({152, 413, 1, 152});
    FocusControl af(&lens);
    af.Start();
    for (int frame = 0; frame < 200; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        // Blurred everywhere, and a little less so next to the end.
        af.Update(lens.pos() > 395 ? 1.34 : 1.0 + 0.3 * (lens.pos() - 152) / 261.0);
        if (af.af_state() == ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED) break;
    }
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED);
}

TEST(FocusControlTest, FindsPeakInNoise) {
    std::mt19937 random(1);
    std::normal_distribution<double> noise(1.0, 0.04);
    double error = 0.0;
    constexpr int kScans = 200;
    for (int scan = 0; scan < kScans; ++scan) {
        // A dim scene: little contrast, between any two positions of the scan.
        const int32_t peak = 190 + scan % 27;
        FakeLensControl lens({152, 413, 1, scan % 2 ? 413 : 152});
        FocusControl af(&lens);
        af.Start();
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_AUTO, ANDROID_CONTROL_AF_TRIGGER_START));
        for (int frame = 0; frame < 200; ++frame) {
            const double distance = (lens.pos() - peak) / 35.0;
            af.Update((0.8 + 0.7 / (1.0 + distance * distance)) * noise(random));
            af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_AUTO));
            if (af.af_state() != ANDROID_CONTROL_AF_STATE_ACTIVE_SCAN) break;
        }
        error += std::abs(lens.pos() - peak);
    }
    RecordProperty("mean_error", std::to_string(error / kScans));
    EXPECT_LT(error / kScans, 6.0);
}

TEST(FocusControlTest, RescansWhenExposureNeverSettles) {
    FakeLensControl lens({205, 323, 1, 205});
    FocusControl af(&lens);
    af.Start();
    for (int frame = 0; frame < 300; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(SharpnessAt(lens.pos(), 230));
    }
    ASSERT_NEAR(lens.pos(), 230, 5);
    for (int frame = 0; frame < 300; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(SharpnessAt(lens.pos(), 290), 0, /*exposure_settled=*/false);
    }
    EXPECT_NEAR(lens.pos(), 290, 5);
}

TEST(FocusControlTest, FastFramesTakeMore) {
    // At 120 fps the frames that show the lens come later, counted in frames.
    FakeLensControl lens({205, 323, 1, 205});
    FocusControl af(&lens);
    af.Start();
    af.SetTiming(4'000'000, 8'000'000, 8'333'333);
    af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
    for (int frame = 0; frame < 3 * FocusControl::kMaxExposureFrames; ++frame) {
        af.Update(1.0, 0, /*exposure_settled=*/false);
        ASSERT_EQ(lens.pos(), 205);
    }
    for (int frame = 0; frame < 200; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(SharpnessAt(lens.pos(), 290));
    }
    EXPECT_EQ(af.af_state(), ANDROID_CONTROL_AF_STATE_PASSIVE_FOCUSED);
    EXPECT_NEAR(lens.pos(), 290, 5);
}

TEST(FocusControlTest, RestsAtInfinity) {
    // The range goes on beyond it.
    FakeLensControl lens({187, 360, 1, 205});
    FocusControl af(&lens);
    af.Start();
    for (int frame = 0; frame < 200; ++frame) {
        af.Prepare(AfSettings(ANDROID_CONTROL_AF_MODE_CONTINUOUS_PICTURE));
        af.Update(1.0);
        if (af.af_state() == ANDROID_CONTROL_AF_STATE_PASSIVE_UNFOCUSED) break;
    }
    EXPECT_EQ(lens.pos(), 205);
}

TEST(FocusControlTest, MeasureSharpnessPrefersDetail) {
    I420Image flat;
    flat.Resize(64, 64);
    std::fill_n(flat.y(), flat.y_stride() * 64, 128);

    I420Image textured;
    textured.Resize(64, 64);
    for (int row = 0; row < 64; ++row) {
        uint8_t* dst = textured.y() + row * textured.y_stride();
        for (int col = 0; col < 64; ++col) {
            dst[col] = (((row / 2) + (col / 2)) & 1) ? 200 : 60;
        }
    }

    EXPECT_DOUBLE_EQ(FocusControl::MeasureSharpness(flat), 0.0);
    EXPECT_GT(FocusControl::MeasureSharpness(textured), 0.5);
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
