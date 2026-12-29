/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include <fcntl.h>
#include <linux/dma-buf.h>
#include <linux/dma-heap.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <random>
#include <string>
#include <utility>

#include <android-base/unique_fd.h>
#include <gtest/gtest.h>

#include "isp/GpuIsp.h"
#include "isp/SoftIsp.h"
#include "isp/Tuning.h"

namespace aidl::android::hardware::camera::mainline {
namespace {

using ::android::base::unique_fd;

constexpr int kWidth = 640;
constexpr int kHeight = 360;
// Padding of the rows, and data before the first one.
constexpr uint32_t kStride = kWidth * 5 / 4 + 32;
constexpr uint32_t kOffset = 4096;

// Compares with the CPU, on a smooth picture: there the way of demosaicing
// does not matter.
class GpuIspTest : public ::testing::Test {
  protected:
    void SetUp() override {
        auto gpu = GpuIsp::Create();
        if (gpu == nullptr) GTEST_SKIP() << "no suitable GPU";
        gpu_.UseGpu(std::move(gpu));
        unique_fd heap(open("/dev/dma_heap/system", O_RDONLY | O_CLOEXEC));
        dma_heap_allocation_data request = {};
        request.len = kOffset + kStride * kHeight;
        request.fd_flags = O_RDWR | O_CLOEXEC;
        if (!heap.ok() || ioctl(heap.get(), DMA_HEAP_IOCTL_ALLOC, &request) != 0) {
            GTEST_SKIP() << "no dma-buf heap";
        }
        dmabuf_.reset(static_cast<int>(request.fd));
        size_ = request.len;
        void* data = mmap(nullptr, size_, PROT_READ | PROT_WRITE, MAP_SHARED, dmabuf_.get(), 0);
        ASSERT_NE(data, MAP_FAILED);
        data_ = static_cast<uint8_t*>(data);
    }
    void TearDown() override {
        gpu_.ReleaseBuffers();
        if (data_ != nullptr) munmap(data_, size_);
    }

    void Fill(uint32_t fourcc) {
        const BayerFormat bayer = *GetBayerFormat(fourcc);
        FillWith(fourcc, [&](int x, int y) {
            // All different, in every direction.
            const double u = static_cast<double>(x) / kWidth;
            const double v = static_cast<double>(y) / kHeight;
            const BayerColor color = bayer.ColorAt(x, y);
            const double light = color == BayerColor::kRed    ? 0.1 + 0.5 * u
                                 : color == BayerColor::kBlue ? 0.6 - 0.4 * v
                                                              : 0.2 + 0.3 * u * v;
            return 64 + light * (1023 - 64);
        });
    }

    // `level` above black, with noise of the standard deviation `sigma`.
    void FillNoise(double level, double sigma, std::mt19937* random) {
        std::normal_distribution<double> noise(64.0 + level, std::max(sigma, 1e-6));
        FillWith(V4L2_PIX_FMT_SRGGB10P, [&](int, int) { return noise(*random); });
    }

    void FillWith(uint32_t fourcc, const std::function<double(int, int)>& sample) {
        Sync(DMA_BUF_SYNC_START);
        for (int y = 0; y < kHeight; ++y) {
            uint8_t* row = data_ + kOffset + y * kStride;
            for (int x = 0; x < kWidth; ++x) {
                const int value = std::clamp(static_cast<int>(std::lround(sample(x, y))), 0, 1023);
                row[x / 4 * 5 + x % 4] = static_cast<uint8_t>(value >> 2);
                uint8_t* low = &row[x / 4 * 5 + 4];
                const int shift = x % 4 * 2;
                *low = static_cast<uint8_t>((*low & ~(3 << shift)) | (value & 3) << shift);
            }
        }
        Sync(DMA_BUF_SYNC_END);
        format_.fourcc = fourcc;
        format_.width = kWidth;
        format_.height = kHeight;
        format_.planes = {{kStride, kStride * kHeight}};
        frame_.planes = {{data_ + kOffset, kStride * kHeight, dmabuf_.get(), size_, kOffset}};
    }

    void Sync(uint64_t flags) {
        dma_buf_sync sync = {.flags = flags | DMA_BUF_SYNC_WRITE};
        ioctl(dmabuf_.get(), DMA_BUF_IOCTL_SYNC, &sync);
    }

    static int MaxDifference(const uint8_t* a, int a_stride, const uint8_t* b, int b_stride,
                             int width, int height) {
        int result = 0;
        for (int y = 0; y < height; ++y) {
            for (int x = 0; x < width; ++x) {
                result = std::max(result, std::abs(a[y * a_stride + x] - b[y * b_stride + x]));
            }
        }
        return result;
    }

    void Compare(const IspOptions& options) {
        const IspParams params = {1.2, 1.1, 1.3};
        I420Image expected;
        I420Image actual;
        ASSERT_TRUE(cpu_.Process(format_, frame_, params, &expected, options));
        ASSERT_TRUE(gpu_.Process(format_, frame_, params, &actual, options));
        ASSERT_TRUE(gpu_.uses_gpu());
        ASSERT_EQ(actual.size(), expected.size());
        EXPECT_FALSE(actual.full_range);
        const int width = expected.width();
        const int height = expected.height();
        EXPECT_LE(MaxDifference(actual.y(), actual.y_stride(), expected.y(), expected.y_stride(),
                                width, height),
                  3);
        EXPECT_LE(MaxDifference(actual.u(), actual.uv_stride(), expected.u(), expected.uv_stride(),
                                width / 2, height / 2),
                  4);
        EXPECT_LE(MaxDifference(actual.v(), actual.uv_stride(), expected.v(), expected.uv_stride(),
                                width / 2, height / 2),
                  4);
    }

    unique_fd dmabuf_;
    size_t size_ = 0;
    uint8_t* data_ = nullptr;
    CaptureFormat format_;
    CapturedFrame frame_;
    SoftIsp cpu_;
    SoftIsp gpu_;
};

TEST_F(GpuIspTest, BayerOrders) {
    for (const uint32_t fourcc : {V4L2_PIX_FMT_SRGGB10P, V4L2_PIX_FMT_SGRBG10P,
                                  V4L2_PIX_FMT_SGBRG10P, V4L2_PIX_FMT_SBGGR10P}) {
        SCOPED_TRACE(fourcc);
        Fill(fourcc);
        Compare({});
        Compare({.half = true, .scale = 0.5});
    }
}

TEST_F(GpuIspTest, Regions) {
    Fill(V4L2_PIX_FMT_SGRBG10P);
    for (const Rect& region : {Rect{0, 0, 320, 180}, Rect{102, 58, 262, 150},
                               Rect{378, 210, 262, 150}, Rect{6, 2, 34, 18}}) {
        SCOPED_TRACE(region.x);
        Compare({.region = region});
        Compare({.half = true, .scale = 0.5, .region = region});
    }
}

TEST_F(GpuIspTest, Scales) {
    Fill(V4L2_PIX_FMT_SRGGB10P);
    I420Image plain;
    ASSERT_TRUE(cpu_.Process(format_, frame_, {}, &plain));
    for (const double scale : {0.6, 0.75, 1.0, 1.2}) {
        SCOPED_TRACE(scale);
        I420Image scaled;
        ASSERT_TRUE(gpu_.Process(format_, frame_, {}, &scaled, {.scale = scale}));
        ASSERT_EQ(scaled.width(), std::lround(kWidth * scale / 2) * 2);
        ASSERT_EQ(scaled.height(), std::lround(kHeight * scale / 2) * 2);
        // The same picture, without a shift.
        for (int y = 4; y < scaled.height() - 4; y += 7) {
            for (int x = 4; x < scaled.width() - 4; x += 7) {
                const int from = plain.y()[static_cast<int>((y + 0.5) / scale) * plain.y_stride() +
                                           static_cast<int>((x + 0.5) / scale)];
                ASSERT_NEAR(scaled.y()[y * scaled.y_stride() + x], from, 3) << x << ", " << y;
            }
        }
    }
}

// The mean and the variance of the brightness of flat, noisy frames.
TEST_F(GpuIspTest, AveragesFrames) {
    std::mt19937 random(1);
    const auto measure = [&](const I420Image& image) {
        double sum = 0.0, square = 0.0;
        int count = 0;
        for (int y = 8; y < image.height() - 8; ++y) {
            for (int x = 8; x < image.width() - 8; ++x, ++count) {
                const double value = image.y()[y * image.y_stride() + x];
                sum += value;
                square += value * value;
            }
        }
        const double mean = sum / count;
        return std::pair(mean, square / count - mean * mean);
    };
    // Digital gain 2, then the sensor's: the brightness stays the same.
    IspParams params = {.digital_gain = 2.0};
    IspOptions options = {.gain = 8.0, .analogue_gain = 4.0};
    I420Image image;
    std::pair<double, double> first, last;
    for (int i = 0; i < 10; ++i) {
        // As much noise as the default of Tuning.
        const double level = i < 5 ? 100.0 : 200.0;
        FillNoise(level, std::sqrt(0.1 * 4.0 * level + 0.05 * 16.0 + 0.3), &random);
        if (i == 5) params.digital_gain = 1.0;
        ASSERT_TRUE(gpu_.Process(format_, frame_, params, &image, options));
        last = measure(image);
        if (i == 0) first = last;
        EXPECT_NEAR(last.first, first.first, 2.0) << i;
    }
    EXPECT_LT(last.second, first.second / 2.5);

    // Something else is not mixed with what was there before.
    FillNoise(20.0, 0.0, &random);
    ASSERT_TRUE(gpu_.Process(format_, frame_, params, &image, options));
    ASSERT_TRUE(gpu_.Process(format_, frame_, params, &image, options));
    const double dark = measure(image).first;
    gpu_.ReleaseBuffers();
    ASSERT_TRUE(gpu_.Process(format_, frame_, params, &image, options));
    EXPECT_NEAR(measure(image).first, dark, 1.0);
}

TEST_F(GpuIspTest, NoTrailsInTheDark) {
    // Something that differs from what is behind it by less than the noise goes away.
    std::mt19937 random(1);
    std::normal_distribution<double> noise;
    const IspOptions options = {.gain = 64.0, .analogue_gain = 32.0};
    I420Image image;
    const auto mean = [&](int left) {
        double sum = 0.0;
        for (int y = 140; y < 220; ++y) {
            for (int x = left; x < left + 80; ++x) sum += image.y()[y * image.y_stride() + x];
        }
        return sum / (80 * 80);
    };
    for (int i = 0; i < 20; ++i) {
        FillWith(V4L2_PIX_FMT_SRGGB10P, [&](int x, int y) {
            const bool inside = i < 18 && x >= 160 && x < 320 && y >= 100 && y < 260;
            const double level = inside ? 47.0 : 40.0;
            // As much noise as the default of Tuning.
            return 64.0 + level +
                   noise(random) * std::sqrt(0.1 * 32.0 * level + 0.05 * 1024.0 + 0.3);
        });
        ASSERT_TRUE(gpu_.Process(format_, frame_, {.digital_gain = 2.0}, &image, options));
        if (i == 17) {
            EXPECT_GE(mean(200), mean(440) + 5.0);
        }
    }
    EXPECT_NEAR(mean(200), mean(440), 1.5);
}

TEST_F(GpuIspTest, LensShading) {
    std::string text;
    for (const char* color : {"red", "green", "blue"}) {
        text += std::string("lens ") + color + " 1000 10000";
        // Twice as much at the right edge.
        for (int i = 0; i < Rendering::kLensPoints; ++i) {
            const int x = i % Rendering::kLensWidth;
            text += " " +
                    std::to_string(1.0 + static_cast<double>(x) / (Rendering::kLensWidth - 1));
        }
        text += "\n";
    }
    SoftIsp isp(std::nullopt, std::nullopt, Tuning::Parse(text));
    isp.UseGpu(GpuIsp::Create());
    std::mt19937 random(1);
    FillNoise(200.0, 0.0, &random);
    I420Image image;
    ASSERT_TRUE(isp.Process(format_, frame_, {}, &image));
    ASSERT_TRUE(isp.uses_gpu());
    const auto srgb = [](double v) { return 16 + 219 * (1.055 * std::pow(v, 1 / 2.4) - 0.055); };
    const uint8_t* row = image.y() + 100 * image.y_stride();
    for (int x = 2; x < kWidth; x += 37) {
        EXPECT_NEAR(row[x], srgb(200.0 / 959.0 * (1.0 + (x + 0.5) / kWidth)), 2.0) << x;
    }
    isp.ReleaseBuffers();
}

TEST_F(GpuIspTest, DeeperColors) {
    const auto brightness = [&](const std::string& tuning, double red, double green) {
        SoftIsp isp(std::nullopt, std::nullopt, Tuning::Parse(tuning));
        isp.UseGpu(GpuIsp::Create());
        const BayerFormat bayer = *GetBayerFormat(V4L2_PIX_FMT_SRGGB10P);
        FillWith(V4L2_PIX_FMT_SRGGB10P, [&](int x, int y) {
            const BayerColor color = bayer.ColorAt(x, y);
            const bool is_green = color != BayerColor::kRed && color != BayerColor::kBlue;
            return 64 + 959 * (color == BayerColor::kRed ? red : is_green ? green : 0.2);
        });
        I420Image image;
        EXPECT_TRUE(isp.Process(format_, frame_, {}, &image));
        EXPECT_TRUE(isp.uses_gpu());
        const double y = image.y()[180 * image.y_stride() + 320];
        isp.ReleaseBuffers();
        return y - 16.0;
    };
    const std::string plain = "matrix 1000 15000 1 0 0 0 1 0 0 0 1\n";
    const std::string deep = plain + "depth 0.1\n";
    // Red, green, and what has little colour.
    EXPECT_NEAR(brightness(deep, 0.6, 0.2) / brightness(plain, 0.6, 0.2), 0.9, 0.02);
    EXPECT_NEAR(brightness(deep, 0.2, 0.5) / brightness(plain, 0.2, 0.5), 0.9, 0.02);
    EXPECT_NEAR(brightness(deep, 0.21, 0.2) / brightness(plain, 0.21, 0.2), 0.99, 0.012);
    EXPECT_NEAR(brightness(deep, 0.2, 0.2), brightness(plain, 0.2, 0.2), 1.0);
}

TEST_F(GpuIspTest, Stills) {
    Fill(V4L2_PIX_FMT_SRGGB10P);
    I420Image image;
    ASSERT_TRUE(gpu_.Process(format_, frame_, {}, &image, {.still_gain = 1.0}));
    EXPECT_TRUE(gpu_.uses_gpu());
    EXPECT_EQ(image.width(), kWidth);
    EXPECT_EQ(image.height(), kHeight);
}

// Merges exposures of `scene`, linear light at a position for the frame with
// that index; 1 is where the reference clips.
class GpuIspHdrTest : public GpuIspTest {
  protected:
    static constexpr double kExposures[] = {1.0 / 4, 1.0 / 16, 2.0, 4.0};

    // With `is_short`, the shortest exposure is the reference.
    void Take(const std::function<double(int, int, int)>& scene, I420Image* plain,
              I420Image* merged, bool is_short = false) {
        std::mt19937 random(7);
        std::normal_distribution<double> noise(0.0, 1.0);
        int index = 0;
        const auto fill = [&](double exposure) {
            FillWith(V4L2_PIX_FMT_SRGGB10P, [&](int x, int y) {
                return 64 + std::min(scene(x, y, index) * exposure, 4.0) * (1023 - 64) +
                       noise(random);
            });
            ++index;
        };
        fill(1.0);
        ASSERT_TRUE(gpu_.Process(format_, frame_, {}, plain, {.still_gain = 1.0}));
        ASSERT_TRUE(gpu_.uses_gpu());
        if (is_short) {
            fill(1.0 / 16);
            ASSERT_TRUE(gpu_.StartHdr(format_, frame_, {}, 16.0));
        } else {
            ASSERT_TRUE(gpu_.StartHdr());
        }
        for (const double exposure : kExposures) {
            fill(exposure);
            ASSERT_TRUE(gpu_.MergeHdr(format_, frame_, {}, 1.0 / exposure));
        }
        ASSERT_TRUE(gpu_.FinishHdr(1.0, merged));
        ASSERT_EQ(merged->width(), kWidth);
        ASSERT_EQ(merged->height(), kHeight);
    }

    static double Mean(const I420Image& image, int x, int y, int size = 12) {
        double sum = 0.0;
        for (int v = y; v < y + size; ++v) {
            for (int u = x; u < x + size; ++u) sum += image.y()[v * image.y_stride() + u];
        }
        return sum / (size * size);
    }
};

TEST_F(GpuIspHdrTest, ShowsWhatWasTooBright) {
    // Bars of up to six times what the reference can show, next to a dark wall.
    I420Image plain, merged;
    Take([](int x, int, int) { return x < 320 ? 0.08 : 1.5 + (x - 320) / 80 * 1.5; }, &plain,
         &merged);
    if (HasFatalFailure() || IsSkipped()) return;
    double last = 0.0;
    for (int bar = 0; bar < 4; ++bar) {
        const int x = 320 + bar * 80 + 34;
        EXPECT_GE(Mean(plain, x, 180), 234.0);
        const double level = Mean(merged, x, 180);
        EXPECT_GT(level, last + 3.0) << bar;
        last = level;
    }
    EXPECT_LE(last, 235.0);
    // The wall gets a little darker, but not black.
    EXPECT_GE(Mean(merged, 150, 180), Mean(plain, 150, 180) - 25.0);
    EXPECT_LE(Mean(merged, 150, 180), Mean(plain, 150, 180));
}

TEST_F(GpuIspHdrTest, NoHolesInTheSky) {
    // Branches in front of a bright sky that are elsewhere in every frame.
    const auto left = [](int index) { return 60 + index * 90; };
    I420Image plain, merged;
    Take([&](int x, int,
             int index) { return x >= left(index) && x < left(index) + 24 ? 0.1 : 8.0; },
         &plain, &merged, true);
    if (HasFatalFailure() || IsSkipped()) return;
    const double sky = Mean(merged, 20, 180);
    EXPECT_LE(sky, 235.0);
    for (int x = 20; x < kWidth - 20; x += 6) {
        // Only where the reference shows one, which is the second frame.
        const bool branch = x + 6 > left(1) - 6 && x < left(1) + 30;
        if (!branch) EXPECT_NEAR(Mean(merged, x, 180, 6), sky, 3.0) << x;
    }
    EXPECT_LE(Mean(merged, left(1) + 9, 180, 6), sky - 60.0);
}

TEST_F(GpuIspHdrTest, EdgesHaveNoColor) {
    // From a wall to the sky, within a few pixels.
    I420Image plain, merged;
    Take(
            [](int x, int y, int) {
                const double from = std::clamp((x + 0.3 * y - 370.0) / 6.0 + 0.5, 0.0, 1.0);
                return 0.1 + 7.9 * from * from * (3.0 - 2.0 * from);
            },
            &plain, &merged, true);
    if (HasFatalFailure() || IsSkipped()) return;
    int most = 0;
    for (int y = 20; y < kHeight / 2 - 20; ++y) {
        for (int x = 20; x < kWidth / 2 - 20; ++x) {
            const int at = y * merged.uv_stride() + x;
            most = std::max({most, std::abs(merged.u()[at] - 128), std::abs(merged.v()[at] - 128)});
        }
    }
    // An ordinary photo of such an edge has as much.
    EXPECT_LE(most, 14);
}

TEST_F(GpuIspHdrTest, KeepsOrdinaryScenes) {
    I420Image plain, merged;
    Take([](int x, int y, int) { return 0.05 + 0.6 * x / kWidth * (y + 100) / kHeight; }, &plain,
         &merged);
    if (HasFatalFailure() || IsSkipped()) return;
    for (int y = 20; y < kHeight - 32; y += 60) {
        for (int x = 20; x < kWidth - 32; x += 60) {
            EXPECT_NEAR(Mean(merged, x, y), Mean(plain, x, y), 3.0) << x << ", " << y;
        }
    }
}

TEST_F(GpuIspHdrTest, NoGhosts) {
    // A bright square that jumps from frame to frame: only where the reference has it.
    I420Image plain, merged;
    Take(
            [](int x, int y, int index) {
                const int left = 60 + index * 110;
                return x >= left && x < left + 70 && y >= 140 && y < 210 ? 0.6 : 0.1;
            },
            &plain, &merged);
    if (HasFatalFailure() || IsSkipped()) return;
    for (int index = 0; index < 5; ++index) {
        const int x = 60 + index * 110 + 29;
        EXPECT_NEAR(Mean(merged, x, 169), Mean(plain, x, 169), 4.0) << index;
    }
}

TEST_F(GpuIspHdrTest, NoGhostsInTheDark) {
    // The same with little contrast, where the reference has next to no light: they
    // differ by less than a level of the sensor, and there is more noise than that.
    const auto left = [](int index) { return 60 + index * 90; };
    I420Image plain, merged;
    Take(
            [&](int x, int y, int index) {
                if (y < 40) return 8.0;
                const bool inside = x >= left(index) && x < left(index) + 80 && y >= 140 && y < 260;
                return inside ? 0.04 : 0.03;
            },
            &plain, &merged, true);
    if (HasFatalFailure() || IsSkipped()) return;
    const double wall = Mean(merged, 20, 180, 30);
    for (int index = 0; index < 6; ++index) {
        const double here = Mean(merged, left(index) + 25, 180, 30);
        if (index == 1) {
            EXPECT_GE(here, wall + 5.0);
        } else {
            EXPECT_NEAR(here, wall, 1.5) << index;
        }
    }
}

TEST_F(GpuIspHdrTest, NeedsAReference) {
    EXPECT_FALSE(gpu_.StartHdr());
    EXPECT_FALSE(cpu_.StartHdr());
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
