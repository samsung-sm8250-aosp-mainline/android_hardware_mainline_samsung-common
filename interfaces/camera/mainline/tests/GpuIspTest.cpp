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

#include <android-base/unique_fd.h>
#include <gtest/gtest.h>

#include "isp/GpuIsp.h"
#include "isp/SoftIsp.h"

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
        Sync(DMA_BUF_SYNC_START);
        for (int y = 0; y < kHeight; ++y) {
            uint8_t* row = data_ + kOffset + y * kStride;
            for (int x = 0; x < kWidth; ++x) {
                // All different, in every direction.
                const double u = static_cast<double>(x) / kWidth;
                const double v = static_cast<double>(y) / kHeight;
                const BayerColor color = bayer.ColorAt(x, y);
                const double light = color == BayerColor::kRed    ? 0.1 + 0.5 * u
                                     : color == BayerColor::kBlue ? 0.6 - 0.4 * v
                                                                  : 0.2 + 0.3 * u * v;
                const int value = static_cast<int>(std::lround(64 + light * (1023 - 64)));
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

TEST_F(GpuIspTest, StillsUseCpu) {
    Fill(V4L2_PIX_FMT_SRGGB10P);
    I420Image expected;
    I420Image actual;
    ASSERT_TRUE(cpu_.Process(format_, frame_, {}, &expected, {.still_gain = 1.0}));
    ASSERT_TRUE(gpu_.Process(format_, frame_, {}, &actual, {.still_gain = 1.0}));
    ASSERT_EQ(actual.size(), expected.size());
    EXPECT_EQ(MaxDifference(actual.y(), actual.y_stride(), expected.y(), expected.y_stride(),
                            expected.width(), expected.height()),
              0);
}

}  // namespace
}  // namespace aidl::android::hardware::camera::mainline
