/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <linux/videodev2.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <random>

#include <gtest/gtest.h>

#include "isp/BayerFormat.h"
#include "isp/Isp3A.h"
#include "isp/SoftIsp.h"
#include "tests/FakeVideoDevice.h"

namespace aidl::android::hardware::camera::mainline {
namespace {

TEST(BayerFormatTest, Formats) {
    auto grbg = GetBayerFormat(V4L2_PIX_FMT_SGRBG10P);
    ASSERT_TRUE(grbg.has_value());
    EXPECT_EQ(grbg->bits, 10);
    EXPECT_EQ(grbg->packing, BayerPacking::kMipi10);
    EXPECT_EQ(grbg->ColorAt(0, 0), BayerColor::kGreenRed);
    EXPECT_EQ(grbg->ColorAt(1, 0), BayerColor::kRed);
    EXPECT_EQ(grbg->ColorAt(0, 1), BayerColor::kBlue);
    EXPECT_EQ(grbg->ColorAt(3, 3), BayerColor::kGreenBlue);
    EXPECT_EQ(grbg->RowBytes(8), 10u);
    EXPECT_EQ(grbg->RowBytes(6), 10u);

    auto bggr = GetBayerFormat(V4L2_PIX_FMT_SBGGR8);
    ASSERT_TRUE(bggr.has_value());
    EXPECT_EQ(bggr->ColorAt(0, 0), BayerColor::kBlue);
    EXPECT_EQ(bggr->ColorAt(1, 1), BayerColor::kRed);

    EXPECT_FALSE(GetBayerFormat(V4L2_PIX_FMT_SGRBG10DPCM8).has_value());
    EXPECT_FALSE(GetBayerFormat(V4L2_PIX_FMT_YUYV).has_value());
}

TEST(BayerFormatTest, Unpack) {
    uint16_t out[4];

    // 0x3ff, 0x000, 0x155, 0x2aa
    const uint8_t mipi10[] = {0xff, 0x00, 0x55, 0xaa, 0b10'01'00'11};
    UnpackBayerRow(*GetBayerFormat(V4L2_PIX_FMT_SRGGB10P), mipi10, 4, out);
    EXPECT_EQ(out[0], 0x3ff);
    EXPECT_EQ(out[1], 0x000);
    EXPECT_EQ(out[2], 0x155);
    EXPECT_EQ(out[3], 0x2aa);

    // 0xabc, 0x123
    const uint8_t mipi12[] = {0xab, 0x12, 0x3c};
    UnpackBayerRow(*GetBayerFormat(V4L2_PIX_FMT_SRGGB12P), mipi12, 2, out);
    EXPECT_EQ(out[0], 0xabc);
    EXPECT_EQ(out[1], 0x123);

    // Little endian, upper bits ignored.
    const uint8_t le16[] = {0xff, 0xff, 0x01, 0x02};
    UnpackBayerRow(*GetBayerFormat(V4L2_PIX_FMT_SRGGB10), le16, 2, out);
    EXPECT_EQ(out[0], 0x3ff);
    EXPECT_EQ(out[1], 0x201);
}

// An 8 bit mosaic with one value per colour.
std::vector<uint8_t> Mosaic(const BayerFormat& format, int width, int height, uint8_t red,
                            uint8_t green, uint8_t blue) {
    std::vector<uint8_t> mosaic(static_cast<size_t>(width) * height);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const BayerColor color = format.ColorAt(x, y);
            mosaic[static_cast<size_t>(y) * width + x] = color == BayerColor::kRed    ? red
                                                         : color == BayerColor::kBlue ? blue
                                                                                      : green;
        }
    }
    return mosaic;
}

TEST(DemosaicTest, FlatColor) {
    for (const uint32_t fourcc :
         {V4L2_PIX_FMT_SBGGR8, V4L2_PIX_FMT_SGBRG8, V4L2_PIX_FMT_SGRBG8, V4L2_PIX_FMT_SRGGB8}) {
        const BayerFormat format = *GetBayerFormat(fourcc);
        constexpr int kWidth = 8;
        constexpr int kHeight = 6;
        const auto mosaic = Mosaic(format, kWidth, kHeight, 200, 100, 50);
        std::vector<uint8_t> argb(kWidth * kHeight * 4);
        DemosaicBilinear(mosaic.data(), kWidth, kHeight, format, argb.data());
        // Every pixel, borders included.
        for (int i = 0; i < kWidth * kHeight; ++i) {
            EXPECT_EQ(argb[4 * i], 50) << "pixel " << i;
            EXPECT_EQ(argb[4 * i + 1], 100) << "pixel " << i;
            EXPECT_EQ(argb[4 * i + 2], 200) << "pixel " << i;
            EXPECT_EQ(argb[4 * i + 3], 255) << "pixel " << i;
        }
    }
}

class SoftIspTest : public ::testing::Test {
  protected:
    // An 8 bit GRBG frame with one value per colour.
    void Run(uint8_t red, uint8_t green, uint8_t blue, const IspParams& params = {}) {
        const BayerFormat bayer = *GetBayerFormat(V4L2_PIX_FMT_SGRBG8);
        data_ = Mosaic(bayer, kWidth, kHeight, red, green, blue);
        CaptureFormat format;
        format.fourcc = V4L2_PIX_FMT_SGRBG8;
        format.width = kWidth;
        format.height = kHeight;
        format.planes = {{kWidth, kWidth * kHeight}};
        CapturedFrame frame;
        frame.planes = {{data_.data(), data_.size()}};
        ASSERT_TRUE(isp_.Process(format, frame, params, &image_));
    }

    static constexpr int kWidth = 64;
    static constexpr int kHeight = 48;
    SoftIsp isp_;
    std::vector<uint8_t> data_;
    I420Image image_;
};

TEST_F(SoftIspTest, Gray) {
    Run(128, 128, 128);
    const IspStats& stats = isp_.stats();
    ASSERT_TRUE(stats.valid);
    // (128 - 16) / (255 - 16)
    EXPECT_NEAR(stats.red, 0.4686, 0.001);
    EXPECT_NEAR(stats.green, 0.4686, 0.001);
    EXPECT_NEAR(stats.blue, 0.4686, 0.001);
    EXPECT_EQ(stats.saturated, 0.0);

    ASSERT_EQ(image_.width(), kWidth);
    ASSERT_EQ(image_.height(), kHeight);
    // Gray: neutral chroma.
    EXPECT_NEAR(image_.u()[0], 128, 2);
    EXPECT_NEAR(image_.v()[0], 128, 2);
}

TEST_F(SoftIspTest, StillHighlightRollOffDoesNotChangePreview) {
    IspParams params;
    params.digital_gain = 2.0;
    Run(144, 144, 144, params);
    const int preview = image_.y()[0];
    CaptureFormat format{V4L2_PIX_FMT_SGRBG8, kWidth, kHeight, {{kWidth, kWidth * kHeight}}};
    CapturedFrame frame;
    frame.planes = {{data_.data(), data_.size()}};
    ASSERT_TRUE(isp_.Process(format, frame, params, &image_, {.still_gain = 2.0}));
    EXPECT_LT(image_.y()[0], preview);
    EXPECT_NEAR(image_.u()[0], 128, 2);
    EXPECT_NEAR(image_.v()[0], 128, 2);
    ASSERT_TRUE(isp_.Process(format, frame, params, &image_));
    EXPECT_EQ(image_.y()[0], preview);
}

TEST_F(SoftIspTest, HighGainSmoothsFlatAreasWithoutCrossingEdges) {
    Run(64, 64, 64);
    CaptureFormat format{V4L2_PIX_FMT_SGRBG8, kWidth, kHeight, {{kWidth, kWidth * kHeight}}};
    CapturedFrame frame;
    frame.planes = {{data_.data(), data_.size()}};
    for (int y = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x) {
            data_[y * kWidth + x] = x < kWidth / 2 ? 64 + (x % 4 < 2 ? 2 : -2) : 180;
        }
    }
    ASSERT_TRUE(isp_.Process(format, frame, {}, &image_, {.still_gain = 1.0}));
    const auto contrast = [this]() {
        const auto* row = image_.y() + 8 * kWidth;
        return std::abs(row[8] - row[10]);
    };
    const int before = contrast();
    ASSERT_TRUE(isp_.Process(format, frame, {}, &image_, {.still_gain = 8.0}));
    EXPECT_LT(contrast(), before);
    EXPECT_GT(image_.y()[8 * kWidth + 35] - image_.y()[8 * kWidth + 29], 50);
}

TEST_F(SoftIspTest, WhiteBalanceGains) {
    // Too red and not blue enough, until balanced.
    Run(200, 100, 50);
    const uint8_t v_unbalanced = image_.v()[0];
    EXPECT_GT(isp_.stats().red, isp_.stats().green);
    EXPECT_LT(isp_.stats().blue, isp_.stats().green);

    IspParams params;
    params.red_gain = isp_.stats().green / isp_.stats().red;
    params.blue_gain = isp_.stats().green / isp_.stats().blue;
    Run(200, 100, 50, params);
    EXPECT_LT(image_.v()[0], v_unbalanced);
    EXPECT_NEAR(image_.u()[0], 128, 3);
    EXPECT_NEAR(image_.v()[0], 128, 3);
    // The statistics do not depend on the gains.
    EXPECT_GT(isp_.stats().red, isp_.stats().green);
}

TEST_F(SoftIspTest, Clipped) {
    Run(255, 255, 255);
    EXPECT_EQ(isp_.stats().saturated, 1.0);
}

TEST_F(SoftIspTest, ShortFrame) {
    CaptureFormat format;
    format.fourcc = V4L2_PIX_FMT_SGRBG8;
    format.width = kWidth;
    format.height = kHeight;
    format.planes = {{kWidth, kWidth * kHeight}};
    std::vector<uint8_t> data(kWidth);
    CapturedFrame frame;
    frame.planes = {{data.data(), data.size()}};
    EXPECT_FALSE(isp_.Process(format, frame, {}, &image_));
}

TEST_F(SoftIspTest, StatsBlocks) {
    Run(128, 128, 128);
    EXPECT_NEAR(isp_.stats().metering_weight, 1.0, 0.01);
    EXPECT_NEAR(isp_.stats().highlight, 0.4686, 0.02);
    EXPECT_NEAR(isp_.stats().awb_red, 0.4686, 0.001);
}

TEST(SoftIspCcmTest, IdentitySkipsSaturation) {
    const BayerFormat bayer = *GetBayerFormat(V4L2_PIX_FMT_SGRBG8);
    constexpr int kWidth = 64;
    constexpr int kHeight = 48;
    auto data = Mosaic(bayer, kWidth, kHeight, 200, 100, 50);
    CaptureFormat format;
    format.fourcc = V4L2_PIX_FMT_SGRBG8;
    format.width = kWidth;
    format.height = kHeight;
    format.planes = {{kWidth, kWidth * kHeight}};
    CapturedFrame frame;
    frame.planes = {{data.data(), data.size()}};

    SoftIsp plain;
    I420Image plain_image;
    ASSERT_TRUE(plain.Process(format, frame, {}, &plain_image));

    SoftIsp corrected(std::nullopt,
                      std::array<double, 9>{1, 0, 0, 0, 1, 0, 0, 0, 1});
    I420Image corrected_image;
    ASSERT_TRUE(corrected.Process(format, frame, {}, &corrected_image));
    EXPECT_LT(std::abs(corrected_image.v()[0] - 128), std::abs(plain_image.v()[0] - 128));
    EXPECT_NEAR(corrected_image.y()[0], plain_image.y()[0], 2);
}

// A frame whose left half is dark and whose right half is bright.
class SoftIspViewTest : public ::testing::Test {
  protected:
    static constexpr int kSize = 64;

    void SetUp() override {
        for (int y = 0; y < kSize; ++y) {
            for (int x = 0; x < kSize; ++x) data_[y * kSize + x] = x < kSize / 2 ? 30 : 120;
        }
        format_.fourcc = V4L2_PIX_FMT_SRGGB8;
        format_.width = kSize;
        format_.height = kSize;
        format_.planes = {{kSize, kSize * kSize}};
        frame_.planes = {{data_.data(), data_.size()}};
    }

    double Metered() const {
        return isp_.stats().metering_weight *
               (isp_.stats().red + 2 * isp_.stats().green + isp_.stats().blue) / 4;
    }

    std::vector<uint8_t> data_ = std::vector<uint8_t>(kSize * kSize);
    CaptureFormat format_;
    CapturedFrame frame_;
    SoftIsp isp_{0};
    I420Image image_;
};

TEST_F(SoftIspViewTest, Half) {
    ASSERT_TRUE(isp_.Process(format_, frame_, {}, &image_));
    const int dark = image_.y()[8 * kSize + 8];
    const int bright = image_.y()[8 * kSize + 56];
    const double red = isp_.stats().red;
    IspOptions options;
    options.half = true;
    ASSERT_TRUE(isp_.Process(format_, frame_, {}, &image_, options));
    EXPECT_EQ(image_.size(), (Size{kSize / 2, kSize / 2}));
    EXPECT_NEAR(image_.y()[4 * kSize / 2 + 4], dark, 1);
    EXPECT_NEAR(image_.y()[4 * kSize / 2 + 28], bright, 1);
    EXPECT_DOUBLE_EQ(isp_.stats().red, red);
}

TEST_F(SoftIspViewTest, Region) {
    IspOptions options;
    options.region = {33, 10, 20, 20};
    ASSERT_TRUE(isp_.Process(format_, frame_, {}, &image_, options));
    // Whole blocks around it.
    EXPECT_EQ(isp_.region(), (Rect{32, 8, 24, 24}));
    EXPECT_EQ(image_.size(), (Size{24, 24}));
    // AE looks at what is visible.
    EXPECT_NEAR(Metered(), 120 / 255.0, 0.03);
}

TEST_F(SoftIspViewTest, Sharpness) {
    std::mt19937 random(1);
    IspOptions options;
    options.focus = {8, 8, 48, 48};
    // The mean of a few frames of `amplitude` high waves with `noise`.
    const auto measure = [&](double level, double amplitude, double noise) {
        std::normal_distribution<double> deviation(0.0, noise);
        double sum = 0.0;
        constexpr int kFrames = 50;
        for (int i = 0; i < kFrames; ++i) {
            for (int y = 0; y < kSize; ++y) {
                for (int x = 0; x < kSize; ++x) {
                    const double wave = amplitude * std::sin((x + y) * 0.6);
                    data_[y * kSize + x] =
                            static_cast<uint8_t>(std::lround(level + wave + deviation(random)));
                }
            }
            EXPECT_TRUE(isp_.Process(format_, frame_, {}, &image_, options));
            sum += isp_.stats().sharpness;
        }
        return sum / kFrames;
    };
    const double sharp = measure(100.0, 20.0, 0.01);
    // Neither noise nor the brightness matter much.
    EXPECT_NEAR(measure(100.0, 20.0, 5.0) / sharp, 1.0, 0.15);
    EXPECT_NEAR(measure(50.0, 10.0, 0.01) / sharp, 1.0, 0.1);
    EXPECT_LT(measure(100.0, 0.0, 5.0), 0.15 * sharp);
    EXPECT_LT(measure(100.0, 5.0, 0.01), 0.15 * sharp);

    options.focus = {};
    ASSERT_TRUE(isp_.Process(format_, frame_, {}, &image_, options));
    EXPECT_EQ(isp_.stats().sharpness, 0.0);
}

TEST_F(SoftIspViewTest, SpotMetering) {
    IspOptions options;
    options.metering = {4, 4, 16, 16};
    ASSERT_TRUE(isp_.Process(format_, frame_, {}, &image_, options));
    EXPECT_NEAR(Metered(), 30 / 255.0, 0.04);
    options.metering = {44, 40, 16, 16};
    ASSERT_TRUE(isp_.Process(format_, frame_, {}, &image_, options));
    EXPECT_NEAR(Metered(), 120 / 255.0, 0.03);
}

TEST(SoftIspBlackLevelTest, Applied) {
    const BayerFormat bayer = *GetBayerFormat(V4L2_PIX_FMT_SGRBG8);
    constexpr int kWidth = 64;
    constexpr int kHeight = 48;
    auto data = Mosaic(bayer, kWidth, kHeight, 128, 128, 128);
    CaptureFormat format;
    format.fourcc = V4L2_PIX_FMT_SGRBG8;
    format.width = kWidth;
    format.height = kHeight;
    format.planes = {{kWidth, kWidth * kHeight}};
    CapturedFrame frame;
    frame.planes = {{data.data(), data.size()}};
    SoftIsp isp(128);
    I420Image image;
    ASSERT_TRUE(isp.Process(format, frame, {}, &image));
    EXPECT_NEAR(isp.stats().red, 0.0, 0.001);
    EXPECT_LT(image.y()[0], 32);
}

IspStats Stats(double luminance, double saturated = 0.0) {
    return {.valid = true,
            .red = luminance,
            .green = luminance,
            .blue = luminance,
            .saturated = saturated};
}

class Isp3ATest : public ::testing::Test {
  protected:
    void SetUp() override {
        sensor_.controls()[V4L2_CID_EXPOSURE] = 100;
        sensor_.ranges()[V4L2_CID_EXPOSURE] = {4, 1000, 1, 100};
        sensor_.controls()[V4L2_CID_ANALOGUE_GAIN] = 128;
        sensor_.ranges()[V4L2_CID_ANALOGUE_GAIN] = {128, 1024, 1, 128};
        isp_3a_.Start();
    }

    // Feeds the same statistics until AE has applied a change and waited
    // for it.
    void Step(const IspStats& stats) {
        for (int i = 0; i <= Isp3A::kSettleFrames; ++i) isp_3a_.Update(stats);
    }

    int32_t exposure() { return *sensor_.GetControl(V4L2_CID_EXPOSURE); }
    int32_t gain() { return *sensor_.GetControl(V4L2_CID_ANALOGUE_GAIN); }

    FakeVideoDevice sensor_{FakeVideoDevice::UvcInfo("v4l-subdev0", "/sys/devices/test"), {}};
    Isp3A isp_3a_{&sensor_};
};

TEST_F(Isp3ATest, LowerTargetReducesExposure) {
    Isp3A controller(&sensor_, 0.20);
    controller.Start();
    controller.Update(Stats(0.20));
    EXPECT_EQ(exposure(), 100);
    controller.Update(Stats(0.24));
    EXPECT_LT(exposure(), 100);
}

TEST_F(Isp3ATest, GrayWorld) {
    isp_3a_.SetLocks(/*ae=*/true, /*awb=*/false);
    isp_3a_.Update({.valid = true, .red = 0.1, .green = 0.2, .blue = 0.4});
    // Gray world would give 2.0 / 0.5; the locus clamp caps the ratio at 3.
    EXPECT_NEAR(isp_3a_.params().red_gain, 1.732, 0.001);
    EXPECT_NEAR(isp_3a_.params().blue_gain, 0.577, 0.001);
    // Then gradually.
    isp_3a_.Update({.valid = true, .red = 0.2, .green = 0.2, .blue = 0.2});
    EXPECT_GT(isp_3a_.params().red_gain, 1.0);
    EXPECT_LT(isp_3a_.params().red_gain, 2.0);
}

TEST_F(Isp3ATest, ConvergedDoesNothing) {
    isp_3a_.Update(Stats(Isp3A::kTargetLuminance * 1.05));
    EXPECT_EQ(exposure(), 100);
    EXPECT_EQ(gain(), 128);
    EXPECT_EQ(isp_3a_.params().digital_gain, 1.0);
}

TEST_F(Isp3ATest, DarkRaisesExposureThenGain) {
    Step(Stats(Isp3A::kTargetLuminance / 4));
    EXPECT_GT(exposure(), 100);
    EXPECT_EQ(gain(), 128);

    // Pitch dark: exposure, then gain, then digital gain run out.
    for (int i = 0; i < 20; ++i) Step(Stats(0.001));
    EXPECT_EQ(exposure(), 1000);
    EXPECT_EQ(gain(), 1024);
    EXPECT_DOUBLE_EQ(isp_3a_.params().digital_gain, Isp3A::kMaxDigitalGain);
}

TEST_F(Isp3ATest, DarkScenesStayDarker) {
    // What AE makes of a scene that needs this much of the longest exposure.
    const auto settle = [&](double needed) {
        double luminance = 0.0;
        for (int i = 0; i < 30; ++i) {
            const double total = exposure() / 1000.0 * gain() / 128.0;
            luminance = Isp3A::kTargetLuminance * total / needed;
            Step(Stats(std::min(luminance, 0.9)));
        }
        return luminance * isp_3a_.params().digital_gain / Isp3A::kTargetLuminance;
    };
    EXPECT_NEAR(settle(0.5), 1.0, 0.16);
    const double dark = settle(20.0);
    EXPECT_GT(dark, 0.6);
    EXPECT_LT(dark, 0.9);
}

TEST_F(Isp3ATest, ClippedLowersExposure) {
    Step(Stats(Isp3A::kTargetLuminance, /*saturated=*/0.3));
    EXPECT_LT(exposure(), 100);
}

TEST_F(Isp3ATest, WaitsForChangesToShow) {
    isp_3a_.Update(Stats(Isp3A::kTargetLuminance / 4));
    const int32_t changed = exposure();
    EXPECT_NE(changed, 100);
    // The next frames still show the old exposure.
    isp_3a_.Update(Stats(Isp3A::kTargetLuminance / 4));
    EXPECT_EQ(exposure(), changed);
}

TEST_F(Isp3ATest, Locked) {
    isp_3a_.SetLocks(true, true);
    isp_3a_.Update({.valid = true, .red = 0.01, .green = 0.02, .blue = 0.04});
    EXPECT_EQ(exposure(), 100);
    EXPECT_EQ(isp_3a_.params().red_gain, 1.0);
}

TEST_F(Isp3ATest, HighlightProtection) {
    IspStats stats = Stats(Isp3A::kTargetLuminance / 4);
    Step(stats);
    const int32_t unprotected = exposure();
    // Highlights hold the exposure back, but not down in the dark.
    SetUp();
    stats.highlight = 0.99;
    Step(stats);
    EXPECT_GT(exposure(), 100);
    EXPECT_LT(exposure(), unprotected);

    // Bright enough to see something: highlights win.
    SetUp();
    stats = Stats(Isp3A::kTargetLuminance / 1.8);
    stats.highlight = 0.99;
    Step(stats);
    EXPECT_EQ(exposure(), 100);
}

TEST_F(Isp3ATest, SpotIgnoresHighlights) {
    isp_3a_.SetSpotMetering(/*spot=*/true, /*changed=*/true);
    EXPECT_FALSE(isp_3a_.converged());
    IspStats stats = Stats(Isp3A::kTargetLuminance / 1.8);
    stats.highlight = 0.99;
    Step(stats);
    EXPECT_GT(exposure(), 100);
}

TEST_F(Isp3ATest, CompensationAppliesAtOnce) {
    // Also with AE locked, as Android defines it.
    isp_3a_.SetLocks(/*ae=*/true, /*awb=*/true);
    isp_3a_.SetAeCompensation(1.0);
    EXPECT_EQ(exposure(), 200);
    isp_3a_.SetAeCompensation(1.0);
    EXPECT_EQ(exposure(), 200);
    isp_3a_.SetAeCompensation(-1.0);
    EXPECT_EQ(exposure(), 50);
    isp_3a_.SetAeCompensation(0.0);
    EXPECT_EQ(exposure(), 100);
}

TEST_F(Isp3ATest, Converges) {
    for (int i = 0; i < 40 && !isp_3a_.converged(); ++i) {
        // A scene that reaches the target at three times the exposure.
        isp_3a_.Update(Stats(Isp3A::kTargetLuminance * exposure() / 300.0));
    }
    EXPECT_TRUE(isp_3a_.converged());
    EXPECT_NEAR(exposure(), 300, 45);
}

// A sensor whose exposure is limited by its frame length, like real ones.
class FrameLengthSensor : public ControlDevice {
  public:
    bool HasControl(uint32_t id) override { return GetControlRange(id).has_value(); }
    std::optional<int32_t> GetControl(uint32_t id) override {
        if (id == V4L2_CID_VBLANK) return vblank;
        if (id == V4L2_CID_EXPOSURE) return exposure;
        if (id == V4L2_CID_ANALOGUE_GAIN) return gain;
        return std::nullopt;
    }
    bool SetControl(uint32_t id, int32_t value) override {
        if (id == V4L2_CID_VBLANK) {
            vblank = value;
            exposure = std::min(exposure, kHeight + vblank - 10);
        } else if (id == V4L2_CID_EXPOSURE) {
            EXPECT_LE(value, kHeight + vblank - 10);
            exposure = value;
        } else {
            gain = value;
        }
        return true;
    }
    std::optional<ControlRange> GetControlRange(uint32_t id) override {
        if (id == V4L2_CID_VBLANK) return ControlRange{100, 60000, 1, 100};
        if (id == V4L2_CID_EXPOSURE) return ControlRange{4, kHeight + vblank - 10, 1, 100};
        if (id == V4L2_CID_ANALOGUE_GAIN) return ControlRange{16, 128, 1, 16};
        return std::nullopt;
    }

    static constexpr int32_t kHeight = 900;
    int32_t vblank = 100;
    int32_t exposure = 100;
    int32_t gain = 16;
};

TEST(Isp3AFrameLengthTest, LongerFramesOnlyWhenAllowed) {
    FrameLengthSensor sensor;
    Isp3A isp_3a(&sensor);
    isp_3a.Start(FrameLengthSensor::kHeight);
    for (int i = 0; i < 60; ++i) isp_3a.Update(Stats(0.001));
    EXPECT_EQ(sensor.vblank, 100);
    EXPECT_EQ(sensor.exposure, 990);
    EXPECT_EQ(sensor.gain, 128);

    // From 30 down to 15 fps.
    isp_3a.SetMaxFrameScale(2.0);
    for (int i = 0; i < 60; ++i) isp_3a.Update(Stats(0.001));
    EXPECT_EQ(sensor.vblank, 1100);
    EXPECT_EQ(sensor.exposure, 1990);
    EXPECT_DOUBLE_EQ(isp_3a.frame_scale(), 2.0);

    // A fixed frame rate is back at once.
    isp_3a.SetMaxFrameScale(1.0);
    EXPECT_EQ(sensor.vblank, 100);
    EXPECT_EQ(sensor.exposure, 990);
    EXPECT_DOUBLE_EQ(isp_3a.frame_scale(), 1.0);

    // And so it is with enough light.
    isp_3a.SetMaxFrameScale(2.0);
    for (int i = 0; i < 60; ++i) isp_3a.Update(Stats(0.001));
    EXPECT_EQ(sensor.vblank, 1100);
    for (int i = 0; i < 60; ++i) isp_3a.Update(Stats(0.9));
    EXPECT_EQ(sensor.vblank, 100);
    EXPECT_EQ(sensor.gain, 16);
}

TEST_F(Isp3ATest, CenterMetering) {
    IspStats stats = Stats(Isp3A::kTargetLuminance);
    stats.metering_weight = 2.0;
    Step(stats);
    EXPECT_LT(exposure(), 100);
}

TEST(Isp3AWithoutSensorTest, DigitalGainOnly) {
    Isp3A isp_3a(nullptr);
    isp_3a.Start();
    isp_3a.Update(Stats(Isp3A::kTargetLuminance / 2));
    EXPECT_GT(isp_3a.params().digital_gain, 1.0);
    Isp3A bright(nullptr);
    bright.Start();
    bright.Update(Stats(Isp3A::kTargetLuminance * 2));
    EXPECT_LT(bright.params().digital_gain, 1.0);
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
