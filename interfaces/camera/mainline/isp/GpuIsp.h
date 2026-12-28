/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "convert/Image.h"
#include "device/StreamPlanner.h"
#include "isp/BayerFormat.h"
#include "isp/HdrLook.h"
#include "isp/Tuning.h"

namespace aidl::android::hardware::camera::mainline {

// The part of SoftIsp that turns a raw frame into an image, on the GPU with
// Vulkan compute shaders (see shaders/). It reads the capture buffer in place,
// averages it with the previous frames against noise and scales to any size. Loads the Vulkan
// driver at runtime: without one, or without the features it needs, there is no GpuIsp.
class GpuIsp {
  public:
    struct Job {
        BayerFormat bayer;
        // The capture buffer, and where the frame is in it.
        int dmabuf = -1;
        size_t dmabuf_size = 0;
        uint32_t offset = 0;
        uint32_t stride = 0;
        Size frame;
        // Even position and size; of whole blocks of 4 when `half`.
        Rect region;
        bool half = false;
        // Size of the output, which shows `region`.
        Size output;
        double black = 0;
        int white = 0;
        // Red, green and blue, including digital gain.
        std::array<double, 3> gains = {1.0, 1.0, 1.0};
        // What to take from them afterwards.
        std::array<double, 3> veil = {};
        // Of the sensor to light, in any unit; 0 when not known.
        double sensitivity = 0.0;
        // 0: plain interpolation, for noisy frames; 1: sharpest.
        double detail = 1.0;
        double saturation = 1.0;
        // How long the whole frame may take; 0 for as long as it needs. When that
        // is exceeded for some time, less noise is removed.
        double budget_ms = 0.0;
        // What the sensor and the lens need. Only used by Submit().
        const Rendering* rendering = nullptr;
    };

    // Null when there is no suitable GPU.
    static std::unique_ptr<GpuIsp> Create();
    virtual ~GpuIsp() = default;

    static bool Supports(const BayerFormat& bayer);

    // Starts a job. False when it failed, after which the GPU should not be
    // used any more.
    virtual bool Submit(const Job& job) = 0;
    // Waits for the job and lends its result to `out`. The memory is reused
    // once no image refers to it.
    virtual bool Finish(I420Image* out) = 0;

    // An HDR image is that of the last job, which has to be finished, made again
    // after merging it with frames of other exposures. Each of these waits for the
    // GPU, and is false when it failed.
    virtual bool StartHdr() = 0;
    // The same, but it shows what `job` does, a shorter exposure in which nothing is too
    // bright: where something moved, that is what is left. See MergeHdr().
    virtual bool StartHdr(const Job& job, double ratio) = 0;
    // Only the buffer, the levels and the noise of `job` matter. `ratio` is how much
    // more the sensor made of the light in the last job.
    virtual bool MergeHdr(const Job& job, double ratio) = 0;
    // What MakeHdrLook() needs to know.
    virtual bool MeasureHdr(HdrLight* light) = 0;
    virtual bool FinishHdr(const HdrLook& look, I420Image* out) = 0;
    // Lets go of the capture buffers seen so far, and forgets the previous
    // frames. To be called before the buffers are freed.
    virtual void ReleaseBuffers() = 0;
};

}  // namespace aidl::android::hardware::camera::mainline
