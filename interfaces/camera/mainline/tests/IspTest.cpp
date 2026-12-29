/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <linux/videodev2.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <memory>
#include <numbers>
#include <random>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "isp/BayerFormat.h"
#include "isp/FlickerDetector.h"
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

TEST(SoftIspLightTest, ComparesFrames) {
    constexpr int kSide = 640;
    const CaptureFormat format{V4L2_PIX_FMT_SGRBG8, kSide, kSide, {{kSide, kSide * kSide}}};
    std::vector<uint8_t> data(kSide * kSide);
    CapturedFrame frame;
    frame.planes = {{data.data(), data.size()}};
    // Darker to brighter, and too bright on the right.
    const auto expose = [&data](double light) {
        for (int y = 0; y < kSide; ++y) {
            for (int x = 0; x < kSide; ++x) {
                data[y * kSide + x] = std::clamp(16.0 + light * x * 0.6, 0.0, 255.0);
            }
        }
    };
    SoftIsp isp;
    I420Image image;
    expose(1.0);
    // Nothing to compare with.
    EXPECT_EQ(isp.MeasureLight(format, frame, {}), 0.0);
    ASSERT_TRUE(isp.Process(format, frame, {}, &image, {.still_gain = 1.0}));
    EXPECT_NEAR(isp.MeasureLight(format, frame, {}), 1.0, 1e-6);
    for (const double light : {1.0 / 16, 1.0 / 8, 1.0 / 4, 2.0, 4.0}) {
        expose(light);
        EXPECT_NEAR(std::log2(isp.MeasureLight(format, frame, {}) / light), 0.0, 0.2) << light;
    }
    // Everything too bright.
    std::fill(data.begin(), data.end(), 255);
    EXPECT_EQ(isp.MeasureLight(format, frame, {}), 0.0);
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

TEST_F(SoftIspTest, ZoneStatistics) {
    // Noise around the black level, brighter light in one corner.
    constexpr int kWidth = 1024, kHeight = 768;
    CaptureFormat format = {
            .fourcc = V4L2_PIX_FMT_SGRBG10, .width = kWidth, .height = kHeight, .planes = {{}}};
    std::vector<uint16_t> samples(kWidth * kHeight);
    std::mt19937 random(1);
    std::normal_distribution<double> noise(0.0, 12.0);
    const double red = 0.5, blue = 0.7;
    for (int y = 0; y < kHeight; ++y) {
        for (int x = 0; x < kWidth; ++x) {
            const double light = x < 256 && y < 256 ? 300.0 : 4.0;
            const double color = y % 2 == 0 && x % 2 == 1   ? red
                                 : y % 2 == 1 && x % 2 == 0 ? blue
                                                            : 1;
            samples[y * kWidth + x] =
                    static_cast<uint16_t>(std::lround(64.0 + light * color + noise(random)));
        }
    }
    CapturedFrame frame;
    frame.planes.push_back({.data = reinterpret_cast<const uint8_t*>(samples.data()),
                            .bytes_used = samples.size() * 2});
    SoftIsp isp(64);
    I420Image image;
    ASSERT_TRUE(isp.Process(format, frame, {}, &image));
    const IspStats& stats = isp.stats();
    ASSERT_FALSE(stats.zones.empty());
    EXPECT_GT(stats.zone_count, static_cast<int>(stats.zones.size()));
    for (const auto& zone : stats.zones) {
        if (zone[1] < 0.2f) continue;
        EXPECT_NEAR(zone[0] / zone[1], red, 0.05);
        EXPECT_NEAR(zone[2] / zone[1], blue, 0.05);
    }
    // Neither what is below the black level nor the noise makes it brighter, or
    // darker.
    EXPECT_NEAR(stats.dark[0], 4.0 * red / 959.0, 0.0025);
    EXPECT_NEAR(stats.dark[1], 4.0 / 959.0, 0.0025);
    EXPECT_NEAR(stats.dark[2], 4.0 * blue / 959.0, 0.0025);
    ASSERT_GE(stats.rows.size(), 16u);
    EXPECT_GT(stats.rows.front(), 2.0f * stats.rows.back());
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
    static constexpr int64_t kFrameNs = 33'333'333;

    void SetUp() override {
        sensor_.controls()[V4L2_CID_EXPOSURE] = 100;
        sensor_.ranges()[V4L2_CID_EXPOSURE] = {4, 1000, 1, 100};
        sensor_.controls()[V4L2_CID_ANALOGUE_GAIN] = 128;
        sensor_.ranges()[V4L2_CID_ANALOGUE_GAIN] = {128, 1024, 1, 128};
        isp_3a_.Start();
    }

    // A frame with these statistics.
    void Frame(const IspStats& stats) {
        now_ns_ += kFrameNs;
        isp_3a_.BeginFrame(now_ns_, now_ns_);
        isp_3a_.Update(stats);
    }
    // Frames of a scene that reaches the target with this exposure, in lines at
    // the lowest gain. The brightness of the last one, relative to the target.
    double Settle(double needed, int frames = 60, IspStats stats = Stats(0.0)) {
        double brightness = 0.0;
        for (int i = 0; i < frames; ++i) {
            now_ns_ += kFrameNs;
            isp_3a_.BeginFrame(now_ns_, now_ns_);
            const double total = exposure() * gain() / 128.0;
            const double light = std::min(Isp3A::kTargetLuminance * total / needed, 0.95);
            stats.red = stats.green = stats.blue = light;
            isp_3a_.Update(stats);
            brightness = light * isp_3a_.params().digital_gain / Isp3A::kTargetLuminance;
        }
        return brightness;
    }

    int32_t exposure() { return *sensor_.GetControl(V4L2_CID_EXPOSURE); }
    int32_t gain() { return *sensor_.GetControl(V4L2_CID_ANALOGUE_GAIN); }

    int64_t now_ns_ = 1'000'000'000;
    FakeVideoDevice sensor_{FakeVideoDevice::UvcInfo("v4l-subdev0", "/sys/devices/test"), {}};
    Isp3A isp_3a_{&sensor_};
};

TEST_F(Isp3ATest, LowerTargetReducesExposure) {
    const auto exposure_for = [&](double target) {
        SetUp();
        Isp3A controller(&sensor_, target);
        controller.Start();
        for (int i = 0; i < 60; ++i) {
            now_ns_ += kFrameNs;
            controller.BeginFrame(now_ns_, now_ns_);
            controller.Update(Stats(0.24 * exposure() / 400.0));
        }
        return exposure();
    };
    EXPECT_NEAR(exposure_for(0.24), 400, 12);
    EXPECT_NEAR(exposure_for(0.12), 200, 6);
}

TEST_F(Isp3ATest, GrayWorld) {
    isp_3a_.SetLocks(/*ae=*/true, /*awb=*/false);
    Frame({.valid = true, .red = 0.1, .green = 0.2, .blue = 0.4});
    // Gray world would give 2.0 / 0.5; the locus clamp caps the ratio at 3.
    EXPECT_NEAR(isp_3a_.params().red_gain, 1.732, 0.001);
    EXPECT_NEAR(isp_3a_.params().blue_gain, 0.577, 0.001);
    // Then gradually.
    Frame({.valid = true, .red = 0.2, .green = 0.2, .blue = 0.2});
    EXPECT_GT(isp_3a_.params().red_gain, 1.0);
    EXPECT_LT(isp_3a_.params().red_gain, 1.732);
}

TEST_F(Isp3ATest, ConvergedDoesNothing) {
    for (int i = 0; i < 10; ++i) Frame(Stats(Isp3A::kTargetLuminance));
    // Little changes are not worth it.
    for (int i = 0; i < 30; ++i) Frame(Stats(Isp3A::kTargetLuminance * 1.08));
    EXPECT_EQ(exposure(), 100);
    EXPECT_EQ(gain(), 128);
    EXPECT_EQ(isp_3a_.params().digital_gain, 1.0);
}

TEST_F(Isp3ATest, DarkRaisesExposureThenGain) {
    Settle(400.0);
    EXPECT_NEAR(exposure(), 400, 12);
    EXPECT_EQ(gain(), 128);

    // Pitch dark: exposure, then gain, then digital gain run out.
    Settle(1e6);
    EXPECT_EQ(exposure(), 1000);
    EXPECT_EQ(gain(), 1024);
    EXPECT_NEAR(isp_3a_.params().digital_gain, Isp3A::kMaxDigitalGain, 0.1);
}

TEST_F(Isp3ATest, DarkScenesStayDarker) {
    EXPECT_NEAR(Settle(500.0), 1.0, 0.04);
    const double dark = Settle(20000.0);
    EXPECT_GT(dark, 0.6);
    EXPECT_LT(dark, 0.9);
}

TEST_F(Isp3ATest, ClippedLowersExposure) {
    for (int i = 0; i < 10; ++i) Frame(Stats(Isp3A::kTargetLuminance, /*saturated=*/0.3));
    EXPECT_LT(exposure(), 100);
}

TEST_F(Isp3ATest, Locked) {
    isp_3a_.SetLocks(true, true);
    for (int i = 0; i < 5; ++i) Frame({.valid = true, .red = 0.01, .green = 0.02, .blue = 0.04});
    EXPECT_EQ(exposure(), 100);
    EXPECT_EQ(isp_3a_.params().red_gain, 1.0);
}

TEST_F(Isp3ATest, HighlightProtection) {
    Settle(400.0);
    const int32_t unprotected = exposure();
    // Highlights hold the exposure back, but not down in the dark.
    IspStats stats = Stats(0.0);
    stats.highlight = 0.99;
    SetUp();
    Settle(400.0, 60, stats);
    EXPECT_GT(exposure(), 150);
    EXPECT_LT(exposure(), unprotected);

    // Bright enough to see something: highlights win.
    SetUp();
    Settle(180.0, 60, stats);
    EXPECT_NEAR(exposure(), 100, 5);

    // Not over what the user chose.
    SetUp();
    isp_3a_.SetSpotMetering(/*spot=*/true, /*changed=*/true);
    EXPECT_FALSE(isp_3a_.converged());
    Settle(180.0, 60, stats);
    EXPECT_NEAR(exposure(), 180, 6);
}

TEST_F(Isp3ATest, CompensationAppliesAtOnce) {
    // Also with AE locked, as Android defines it.
    isp_3a_.SetLocks(/*ae=*/true, /*awb=*/true);
    const auto expect = [&](double ev, int32_t expected) {
        isp_3a_.SetAeCompensation(ev);
        Frame(Stats(0.1));
        EXPECT_NEAR(exposure(), expected, 1) << ev;
    };
    expect(1.0, 200);
    expect(1.0, 200);
    expect(-1.0, 50);
    expect(0.0, 100);
}

TEST_F(Isp3ATest, CenterMetering) {
    IspStats stats = Stats(Isp3A::kTargetLuminance);
    stats.metering_weight = 2.0;
    for (int i = 0; i < 10; ++i) Frame(stats);
    EXPECT_LT(exposure(), 100);
}

// A sensor like real ones: the exposure is limited by the length of its frames,
// and what it is told applies to the frame after the next one that it starts to
// read, as that one is already being exposed.
class RealSensor : public ControlDevice {
  public:
    struct Setting {
        int32_t exposure = 100;
        int32_t gain = 16;
    };

    // It is told things so long after the end of a frame.
    explicit RealSensor(int64_t frame_ns = 33'333'333, int64_t told_after_ns = 500'000)
        : told_after_ns(told_after_ns), frame_ns_(frame_ns) {}

    bool HasControl(uint32_t id) override { return GetControlRange(id).has_value(); }
    std::optional<int32_t> GetControl(uint32_t id) override {
        if (id == V4L2_CID_VBLANK) return vblank;
        if (id == V4L2_CID_EXPOSURE) return told.exposure;
        if (id == V4L2_CID_ANALOGUE_GAIN) return told.gain;
        return std::nullopt;
    }
    bool SetControl(uint32_t id, int32_t value) override {
        if (id == V4L2_CID_VBLANK) {
            vblank = value;
            told.exposure = std::min(told.exposure, kHeight + vblank - 10);
        } else if (id == V4L2_CID_EXPOSURE) {
            EXPECT_LE(value, kHeight + vblank - 10);
            told.exposure = value;
        } else {
            told.gain = value;
        }
        return true;
    }
    std::optional<ControlRange> GetControlRange(uint32_t id) override {
        if (id == V4L2_CID_VBLANK) return ControlRange{100, 60000, 1, 100};
        if (id == V4L2_CID_EXPOSURE) return ControlRange{4, kHeight + vblank - 10, 1, 100};
        if (id == V4L2_CID_ANALOGUE_GAIN) return ControlRange{16, 256, 1, 16};
        return std::nullopt;
    }

    // Until the next frame ends. What it shows is in `shown`.
    void NextFrame() {
        now_ns += frame_ns_ * (kHeight + vblank) / (kHeight + 100);
        shown = next_[0];
        next_[0] = next_[1];
        // Telling it takes a moment as well.
        const bool in_time = told_after_ns + 2'000'000 <= frame_ns_ * vblank / (kHeight + 100);
        (in_time ? next_[0] : next_[1]) = told;
        if (in_time) next_[1] = told;
    }

    static constexpr int32_t kHeight = 900;
    int32_t vblank = 100;
    Setting told;
    Setting shown;
    int64_t now_ns = 5'000'000'000;
    const int64_t told_after_ns;

  private:
    const int64_t frame_ns_;
    Setting next_[2];
};

// The brightness of what comes out, over some frames.
std::vector<double> Watch(RealSensor* sensor, Isp3A* isp_3a, double needed, int frames) {
    std::vector<double> result;
    for (int i = 0; i < frames; ++i) {
        sensor->NextFrame();
        isp_3a->BeginFrame(sensor->now_ns, sensor->now_ns + sensor->told_after_ns);
        const double total = sensor->shown.exposure * sensor->shown.gain / 16.0;
        const double light = std::min(Isp3A::kTargetLuminance * total / needed, 0.95);
        isp_3a->Update(Stats(light));
        result.push_back(light * isp_3a->params().digital_gain / Isp3A::kTargetLuminance);
    }
    return result;
}

TEST(Isp3ASensorTest, LongerFramesOnlyWhenAllowed) {
    RealSensor sensor;
    Isp3A isp_3a(&sensor);
    isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
    Watch(&sensor, &isp_3a, 1e7, 60);
    EXPECT_EQ(sensor.vblank, 100);
    // No less than all there is, although it is not a multiple of the period.
    EXPECT_EQ(sensor.told.exposure, 990);
    EXPECT_EQ(sensor.told.gain, 256);

    // From 30 down to 15 fps.
    isp_3a.SetMaxFrameScale(2.0);
    Watch(&sensor, &isp_3a, 1e7, 60);
    EXPECT_EQ(sensor.vblank, 1100);
    EXPECT_EQ(sensor.told.exposure, 1990);
    EXPECT_DOUBLE_EQ(isp_3a.frame_scale(), 2.0);

    // A fixed frame rate is back at once.
    isp_3a.SetMaxFrameScale(1.0);
    Watch(&sensor, &isp_3a, 1e7, 1);
    EXPECT_EQ(sensor.vblank, 100);
    EXPECT_EQ(sensor.told.exposure, 990);
    EXPECT_DOUBLE_EQ(isp_3a.frame_scale(), 1.0);

    // And so it is with enough light.
    isp_3a.SetMaxFrameScale(2.0);
    Watch(&sensor, &isp_3a, 1e7, 60);
    EXPECT_EQ(sensor.vblank, 1100);
    Watch(&sensor, &isp_3a, 500.0, 60);
    EXPECT_EQ(sensor.vblank, 100);
    EXPECT_EQ(sensor.told.gain, 16);
}

TEST(Isp3ASensorTest, Effort) {
    const auto effort_for = [](double needed) {
        RealSensor sensor(33'333'333);
        Isp3A isp_3a(&sensor);
        isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
        Watch(&sensor, &isp_3a, needed, 60);
        return isp_3a.effort();
    };
    EXPECT_LT(effort_for(700.0), 0.25);
    EXPECT_GT(effort_for(1e7), 0.9);
}

TEST(Isp3ASensorTest, ReachesTheTargetWithoutPassingIt) {
    for (const int fps : {30, 60, 120}) {
        const int64_t frame_ns = 1'000'000'000 / fps;
        for (const double needed : {15.0, 700.0, 3000.0, 9000.0}) {
            RealSensor sensor(frame_ns);
            Isp3A isp_3a(&sensor);
            isp_3a.Start(RealSensor::kHeight, frame_ns, sensor.now_ns);
            // At once when it starts.
            EXPECT_NEAR(Watch(&sensor, &isp_3a, needed, 16).back(), 0.85, 0.25)
                    << fps << " fps, " << needed;
            const double level = Watch(&sensor, &isp_3a, needed, 60).back();
            // Then the light changes, both ways.
            for (const double change : {4.0, 0.25}) {
                const auto seen = Watch(&sensor, &isp_3a, needed * change, fps);
                for (size_t i = 1; i < seen.size(); ++i) {
                    // Never a step back, and none that is visible.
                    const double step = std::log2(seen[i] / seen[i - 1]);
                    EXPECT_GT(change > 1.0 ? step : -step, -0.03)
                            << fps << " fps, " << needed << ", frame " << i;
                    if (seen[i - 1] < 3.9) EXPECT_LT(std::abs(step), 0.75);
                }
                EXPECT_NEAR(std::log2(seen.back() / level), 0.0, 0.35);
                Watch(&sensor, &isp_3a, needed, 2 * fps);
            }
        }
    }
}

TEST(Isp3ASensorTest, DigitalGainFollowsTheSensor) {
    // So dark that all gains are in use: when they change, the frames that still
    // show the old ones get the old digital gain.
    for (const int64_t told_after_ns : {500'000, 9'000'000, 30'000'000}) {
        RealSensor sensor(33'333'333, told_after_ns);
        Isp3A isp_3a(&sensor);
        isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
        Watch(&sensor, &isp_3a, 60000.0, 60);
        EXPECT_GT(isp_3a.params().digital_gain, 1.5);
        isp_3a.SetLocks(/*ae=*/true, /*awb=*/true);
        const double before = Watch(&sensor, &isp_3a, 60000.0, 1).back();
        isp_3a.SetAeCompensation(-3.0);
        for (const double seen : Watch(&sensor, &isp_3a, 60000.0, 6)) {
            const double change = seen / before;
            EXPECT_TRUE(std::abs(change - 1.0) < 0.02 || std::abs(change - 0.125) < 0.005)
                    << change;
        }
        EXPECT_NEAR(Watch(&sensor, &isp_3a, 60000.0, 1).back() / before, 0.125, 0.005);
    }
}

TEST(Isp3ASensorTest, SteadyInSteadyLight) {
    RealSensor sensor;
    Isp3A isp_3a(&sensor);
    isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
    for (const double needed : {333.0, 600.0, 2500.0, 20000.0}) {
        Watch(&sensor, &isp_3a, needed, 90);
        const RealSensor::Setting setting = sensor.told;
        for (int i = 0; i < 90; ++i) {
            // Some noise.
            Watch(&sensor, &isp_3a, needed * (i % 3 == 0 ? 1.04 : 0.98), 1);
            EXPECT_EQ(sensor.told.exposure, setting.exposure) << needed;
            EXPECT_EQ(sensor.told.gain, setting.gain) << needed;
        }
        EXPECT_TRUE(isp_3a.converged());
    }
}

TEST(Isp3ASensorTest, ExposesForWholePeriodsOfTheLight) {
    // A line takes 33.3 us, so 250 of them a period at 120 Hz.
    for (const double needed : {260.0, 420.0, 600.0, 950.0}) {
        RealSensor sensor;
        Isp3A isp_3a(&sensor);
        isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
        EXPECT_NEAR(Watch(&sensor, &isp_3a, needed, 60).back(), 1.0, 0.04);
        const int turns = static_cast<int>(std::lround(sensor.told.exposure / 250.0));
        EXPECT_GE(turns, 1);
        EXPECT_NEAR(sensor.told.exposure, turns * 250, 1) << needed;
    }
    // In sunlight, less than one.
    RealSensor sensor;
    Isp3A isp_3a(&sensor);
    isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
    Watch(&sensor, &isp_3a, 100.0, 60);
    EXPECT_NEAR(sensor.told.exposure, 100, 3);
}

TEST(Isp3ASensorTest, Brackets) {
    const std::vector<double> multiples = {1.0 / 4, 1.0 / 16, 2.0, 4.0};
    for (const int64_t told_after_ns : {500'000, 9'000'000}) {
        // In sunlight, in a room, and in the dark.
        for (const double needed : {100.0, 500.0, 3000.0, 1e7}) {
            SCOPED_TRACE(needed);
            RealSensor sensor(33'333'333, told_after_ns);
            Isp3A isp_3a(&sensor);
            isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
            ASSERT_TRUE(isp_3a.can_bracket());
            Watch(&sensor, &isp_3a, needed, 60);
            const RealSensor::Setting usual = sensor.told;
            EXPECT_EQ(isp_3a.bracket(), -1);

            isp_3a.StartBracket(multiples);
            std::vector<int> seen;
            for (int i = 0; i < 10; ++i) {
                sensor.NextFrame();
                isp_3a.BeginFrame(sensor.now_ns, sensor.now_ns + told_after_ns);
                const double total = sensor.shown.exposure * sensor.shown.gain / 16.0;
                // Knows what each frame shows.
                EXPECT_DOUBLE_EQ(isp_3a.sensitivity(), total) << i;
                EXPECT_LE(sensor.shown.gain, usual.gain);
                EXPECT_EQ(sensor.vblank, 100);
                const int bracket = isp_3a.bracket();
                if (bracket < 0) {
                    EXPECT_EQ(sensor.shown.exposure, usual.exposure) << i;
                    continue;
                }
                seen.push_back(bracket);
                const double usual_total = usual.exposure * usual.gain / 16.0;
                const double most = 990.0 * usual.gain / 16.0;
                const double wanted = std::min(usual_total * multiples[bracket], most);
                // The gain has steps, and lamps have periods.
                EXPECT_NEAR(std::log2(total / wanted), 0.0, 1.0) << bracket;
            }
            EXPECT_EQ(seen, (std::vector<int>{0, 1, 2, 3}));
            EXPECT_EQ(sensor.shown.exposure, usual.exposure);
            EXPECT_EQ(sensor.shown.gain, usual.gain);
        }
    }
}

TEST(Isp3ASensorTest, BracketsWithLateFrames) {
    RealSensor sensor;
    Isp3A isp_3a(&sensor);
    isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
    Watch(&sensor, &isp_3a, 500.0, 60);
    isp_3a.StartBracket({1.0 / 4, 1.0 / 16, 2.0, 4.0});
    // Two frames at once, as something took long. No exposure gets lost.
    sensor.NextFrame();
    const int64_t first_ns = sensor.now_ns;
    sensor.NextFrame();
    isp_3a.BeginFrame(first_ns, sensor.now_ns + sensor.told_after_ns);
    isp_3a.BeginFrame(sensor.now_ns, sensor.now_ns + sensor.told_after_ns + 1'000'000);
    std::vector<int> seen;
    for (int i = 0; i < 10; ++i) {
        sensor.NextFrame();
        isp_3a.BeginFrame(sensor.now_ns, sensor.now_ns + sensor.told_after_ns);
        EXPECT_DOUBLE_EQ(isp_3a.sensitivity(), sensor.shown.exposure * sensor.shown.gain / 16.0);
        if (isp_3a.bracket() >= 0) seen.push_back(isp_3a.bracket());
    }
    EXPECT_EQ(seen, (std::vector<int>{0, 1, 2, 3}));

    // Those that are added go on counting.
    isp_3a.StartBracket({1.0 / 16});
    seen.clear();
    for (int i = 0; i < 6; ++i) {
        sensor.NextFrame();
        isp_3a.BeginFrame(sensor.now_ns, sensor.now_ns + sensor.told_after_ns);
        if (isp_3a.bracket() >= 0) seen.push_back(isp_3a.bracket());
    }
    EXPECT_EQ(seen, std::vector<int>{4});
}

TEST(Isp3ASensorTest, CorrectsBrackets) {
    // The sensor was told later or sooner than it seems, and shows it one frame off.
    for (const auto& [told_after_ns, thought_ns] :
         {std::pair<int64_t, int64_t>{9'000'000, 500'000}, {500'000, 9'000'000}}) {
        SCOPED_TRACE(told_after_ns);
        RealSensor sensor(33'333'333, told_after_ns);
        Isp3A isp_3a(&sensor);
        isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
        Watch(&sensor, &isp_3a, 500.0, 60);
        const double usual = isp_3a.sensitivity();
        isp_3a.StartBracket({1.0 / 16, 1.0 / 8, 1.0 / 4, 4.0});
        std::vector<int> seen;
        int wrong = 0;
        for (int i = 0; i < 10; ++i) {
            sensor.NextFrame();
            isp_3a.BeginFrame(sensor.now_ns, sensor.now_ns + thought_ns);
            const double total = sensor.shown.exposure * sensor.shown.gain / 16.0;
            wrong += std::abs(std::log2(isp_3a.sensitivity() / total)) > 0.5;
            isp_3a.CorrectSensitivity(total);
            EXPECT_DOUBLE_EQ(isp_3a.sensitivity(), total) << i;
            if (isp_3a.bracket() >= 0) seen.push_back(isp_3a.bracket());
        }
        EXPECT_GT(wrong, 0);
        EXPECT_EQ(seen, (std::vector<int>{0, 1, 2, 3}));
        EXPECT_DOUBLE_EQ(isp_3a.sensitivity(), usual);
    }

    // Small differences are not worth it.
    RealSensor sensor;
    Isp3A isp_3a(&sensor);
    isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
    Watch(&sensor, &isp_3a, 500.0, 60);
    const double usual = isp_3a.sensitivity();
    isp_3a.CorrectSensitivity(1.3 * usual);
    EXPECT_DOUBLE_EQ(isp_3a.sensitivity(), usual);
    isp_3a.CorrectSensitivity(0.0);
    EXPECT_DOUBLE_EQ(isp_3a.sensitivity(), usual);
}

TEST(Isp3ASensorTest, StopsBrackets) {
    RealSensor sensor;
    Isp3A isp_3a(&sensor);
    isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
    Watch(&sensor, &isp_3a, 500.0, 60);
    const RealSensor::Setting usual = sensor.told;
    isp_3a.StartBracket({0.25, 0.25, 0.25, 0.25});
    sensor.NextFrame();
    isp_3a.BeginFrame(sensor.now_ns, sensor.now_ns);
    EXPECT_LT(sensor.told.exposure, usual.exposure);
    isp_3a.StopBracket();
    sensor.NextFrame();
    isp_3a.BeginFrame(sensor.now_ns, sensor.now_ns);
    EXPECT_EQ(sensor.told.exposure, usual.exposure);
    EXPECT_EQ(sensor.told.gain, usual.gain);
}

TEST(Isp3ASensorTest, NoBracketsWithoutControls) {
    Isp3A isp_3a(nullptr);
    isp_3a.Start(RealSensor::kHeight, 33'333'333, 0);
    EXPECT_FALSE(isp_3a.can_bracket());
    isp_3a.StartBracket({0.25});
    isp_3a.BeginFrame(1, 1);
    EXPECT_EQ(isp_3a.bracket(), -1);
}

TEST(Isp3ASensorTest, KeepsTheBrightnessOverRestarts) {
    RealSensor sensor;
    Isp3A isp_3a(&sensor);
    isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
    Watch(&sensor, &isp_3a, 3000.0, 60);
    isp_3a.Stop();
    sensor.told = {};
    isp_3a.Start(RealSensor::kHeight, 33'333'333, sensor.now_ns);
    EXPECT_GT(sensor.told.exposure * sensor.told.gain / 16.0, 2000.0);
}

// The brightness of rows under a lamp that flickers `hz` times per second.
std::vector<float> Bands(double hz, double strength, double exposure_s, double end_s,
                         double readout_s, double noise, std::mt19937* random) {
    std::normal_distribution<double> error(1.0, noise);
    std::vector<float> rows(250);
    const double turns = std::numbers::pi * hz * exposure_s;
    const double left = strength * std::sin(turns) / turns;
    for (size_t i = 0; i < rows.size(); ++i) {
        const double at = end_s - readout_s + readout_s * i / rows.size() - exposure_s / 2.0;
        // A scene that is brighter at the top.
        rows[i] = static_cast<float>(0.2 * (1.5 - 1.0 * i / rows.size()) * error(*random) *
                                     (1.0 + left * std::cos(2.0 * std::numbers::pi * hz * at)));
    }
    return rows;
}

TEST(FlickerDetectorTest, TellsTheFrequencies) {
    std::mt19937 random(1);
    for (const double fps : {30.0, 24.0, 15.0}) {
        for (const double hz : {100.0, 120.0, 0.0}) {
            FlickerDetector detector;
            for (int i = 0; i < 90; ++i) {
                const double at = 1000.0 + i / fps;
                detector.Update(Bands(std::max(hz, 1.0), hz > 0.0 ? 0.4 : 0.0, 1.0 / 120.0, at,
                                      0.030, 0.003, &random),
                                static_cast<int64_t>(at * 1e9), 30e6);
            }
            EXPECT_EQ(detector.frequency(), hz == 100.0 ? 100.0 : 120.0) << hz << ", " << fps;
        }
    }
}

TEST(FlickerDetectorTest, MovementIsNoFlicker) {
    std::mt19937 random(1);
    std::uniform_real_distribution<double> step(-0.02, 0.05);
    FlickerDetector detector;
    double position = 0.0;
    for (int i = 0; i < 600; ++i) {
        position += step(random);
        std::vector<float> rows(250);
        for (size_t k = 0; k < rows.size(); ++k) {
            const double at = 1.0 * k / rows.size() + position;
            rows[k] = static_cast<float>(0.2 + 0.1 * std::sin(19.0 * at) +
                                         0.05 * std::sin(43.0 * at));
        }
        detector.Update(rows, 1'000'000'000 + i * 33'333'333ll, 30e6);
    }
    EXPECT_EQ(detector.frequency(), 120.0);
}

// White balance with a calibrated sensor.
class WhiteBalanceTest : public ::testing::Test {
  protected:
    using Color = std::array<double, 3>;

    // As the sensor sees something of this colour in light that makes white so.
    static std::array<float, 3> Seen(const Color& color, double red, double blue) {
        return {static_cast<float>(color[0] * red), static_cast<float>(color[1]),
                static_cast<float>(color[2] * blue)};
    }
    // Zones of these colours, as many as the number.
    static IspStats Scene(const std::vector<std::pair<int, Color>>& things, double red,
                          double blue) {
        IspStats stats = Stats(0.2);
        for (const auto& [count, color] : things) {
            stats.zone_count += count;
            stats.zones.insert(stats.zones.end(), count, Seen(color, red, blue));
        }
        return stats;
    }
    // Red and blue gains for a scene, after a while.
    std::array<double, 2> Gains(const IspStats& stats) {
        for (int i = 0; i < 120; ++i) {
            now_ns_ += 33'333'333;
            isp_3a_.BeginFrame(now_ns_, now_ns_);
            isp_3a_.Update(stats);
        }
        return {isp_3a_.params().red_gain, isp_3a_.params().blue_gain};
    }

    const std::unique_ptr<const Tuning> tuning_ = Tuning::Parse(
            "white 7500 0.415 0.7036\nwhite 6500 0.445 0.685\n"
            "white 5000 0.505 0.5628\nwhite 4000 0.5904 0.4471\n"
            "white 2850 0.7871 0.351\nwhite 2300 0.9266 0.3201\n");
    Isp3A isp_3a_{nullptr, Isp3A::kTargetLuminance, tuning_.get()};
    int64_t now_ns_ = 1'000'000'000;
};

TEST_F(WhiteBalanceTest, FindsWhite) {
    for (const auto& [red, blue] : std::vector<std::pair<double, double>>{
                 {0.445, 0.685}, {0.505, 0.5628}, {0.5904, 0.4471}, {0.7871, 0.351}}) {
        const auto gains =
                Gains(Scene({{400, {0.3, 0.3, 0.3}}, {300, {0.1, 0.1, 0.1}}}, red, blue));
        EXPECT_NEAR(gains[0] * red, 1.0, 0.02);
        EXPECT_NEAR(gains[1] * blue, 1.0, 0.02);
    }
}

TEST_F(WhiteBalanceTest, ColorsDoNotTintTheRest) {
    const Color green = {0.06, 0.2, 0.05}, purple = {0.25, 0.08, 0.28};
    for (const Color& color : {green, purple}) {
        // Something colourful in front of a bit of grey.
        const auto gains = Gains(Scene({{850, color}, {150, {0.2, 0.2, 0.2}}}, 0.505, 0.5628));
        EXPECT_NEAR(gains[0] * 0.505, 1.0, 0.04);
        EXPECT_NEAR(gains[1] * 0.5628, 1.0, 0.04);
        // Nothing else at all: stays as it was.
        const auto after = Gains(Scene({{1000, color}}, 0.505, 0.5628));
        EXPECT_NEAR(after[0], gains[0], 0.03);
        EXPECT_NEAR(after[1], gains[1], 0.03);
    }
}

TEST_F(WhiteBalanceTest, StaysAtTheColorsOfLight) {
    // Orange all over: no lamp is like that.
    const auto gains = Gains(Scene({{1000, {0.5, 0.2, 0.04}}}, 0.505, 0.5628));
    EXPECT_GT(gains[0], 1.0 / 0.93);
    EXPECT_LT(gains[1], 1.0 / 0.31);
}

TEST(Isp3AWithoutSensorTest, DigitalGainOnly) {
    const auto gain_for = [](double luminance) {
        Isp3A isp_3a(nullptr);
        isp_3a.Start();
        for (int i = 1; i <= 60; ++i) {
            isp_3a.BeginFrame(i * 33'333'333ll, i * 33'333'333ll);
            isp_3a.Update(Stats(luminance));
        }
        return isp_3a.params().digital_gain;
    };
    EXPECT_NEAR(gain_for(Isp3A::kTargetLuminance / 2), 2.0, 0.1);
    EXPECT_NEAR(gain_for(Isp3A::kTargetLuminance * 2), 0.5, 0.05);
}

TEST(Isp3AWithoutSensorTest, BlackPoint) {
    Isp3A isp_3a(nullptr);
    isp_3a.Start();
    IspStats stats = Stats(Isp3A::kTargetLuminance);
    stats.dark = {0.012, 0.01, 0.008};
    for (int i = 1; i <= 90; ++i) {
        isp_3a.BeginFrame(i * 33'333'333ll, i * 33'333'333ll);
        isp_3a.Update(stats);
    }
    const auto& black = isp_3a.params().black;
    EXPECT_GT(black[0], black[1]);
    EXPECT_GT(black[1], black[2]);
    EXPECT_GT(black[2], 0.005);
    EXPECT_LT(black[0], 0.012);
    // Nothing is black here, so the darkest parts are not either.
    stats.dark = {0.1, 0.1, 0.1};
    for (int i = 91; i <= 180; ++i) {
        isp_3a.BeginFrame(i * 33'333'333ll, i * 33'333'333ll);
        isp_3a.Update(stats);
    }
    EXPECT_LT(isp_3a.params().black[1], 0.03);
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
