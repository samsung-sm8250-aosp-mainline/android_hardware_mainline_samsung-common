/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_GpuIsp"
#define VK_NO_PROTOTYPES

#include "isp/GpuIsp.h"

#include <dlfcn.h>
#include <fcntl.h>
#include <hardware/hwvulkan.h>
#include <unistd.h>
#include <vndksupport/linker.h>
#include <vulkan/vulkan.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include <android-base/logging.h>
#include <android-base/properties.h>

#include "isp/shaders/Shaders.h"
#include "utils/WorkerPool.h"

namespace aidl::android::hardware::camera::mainline {

namespace {

// A frame takes a few milliseconds.
constexpr uint64_t kTimeoutNs = 1'000'000'000;
// More capture buffers than a stream has.
constexpr uint32_t kMaxInputs = 16;
// One to write, one that is read, and one to spare.
constexpr uint32_t kOutputs = 3;

constexpr VkFormat kMosaicFormat = VK_FORMAT_R16G16B16A16_SFLOAT;
constexpr VkFormat kDevelopedFormat = VK_FORMAT_A2B10G10R10_UNORM_PACK32;

constexpr VkFormat kSmallFormat = VK_FORMAT_R16_SFLOAT;
constexpr VkFormat kCountFormat = VK_FORMAT_R8_UNORM;
// Must match shaders/common.glsl.
constexpr int32_t kSmall = 4;
constexpr int32_t kTile = 16;
// So many tiles look for motion far around, whatever the size of the image.
constexpr Size kFarTiles = {8, 5};
// They do from this Rendering::max_frames on, when there is time for it. With less noise it
// gains little.
constexpr int kNoisyFrames = 12;
// Blocks to denoise around the region, for motion and what lies next to it.
constexpr int32_t kMargin = 16;
// The same for frames of other exposures, which are further apart.
constexpr int32_t kHdrMargin = 64;

// The passes. Some are variants of the same shader.
enum Pass {
    kPrepare,
    kUnpack,
    kFar,
    kFarLevel,
    kMotion,
    kMotionNoisy,
    kLevel,
    kTemporal,
    kTemporalNoisy,
    kSpatial,
    kSpatialLight,
    // From what the spatial pass or, without one, the temporal pass left, or that for HDR.
    kDevelop,
    kDevelopTemporal,
    kDevelopHdr,
    kDirect,
    kDirectTemporal,
    kDirectHdr,
    kScaleCopy,
    kScaleReduce,
    kScaleEnlarge,
    // For HDR.
    kUnpackExposure,
    kUnpackDenoised,
    kMotionExposure,
    kLevelExposure,
    kMergeStart,
    kMergeAdd,
    kMergeAddDenoised,
    kMergeMeasure,
    kLook,
    kSpatialHdr,
    kPassCount
};

// The bindings of the images, in order. Must match the shaders.
enum Binding {
    kParamsBinding,
    kMosaicOut,
    kMosaicIn,
    kDenoisedOut,
    kDenoisedIn,
    kHistoryIn,
    kCountOut,
    kOldCountIn,
    kSmallNewOut,
    kSmallNewIn,
    kSmallDenoisedOut,
    kSmallDenoisedIn,
    kSmallHistoryIn,
    kMotionOut,
    kMotionIn,
    kLensOut,
    kLensIn,
    kCountIn,
    kDevelopedOut,
    kDevelopedIn,
    // Only there for HDR.
    kMerged,
    kWorth,
    kLookOut,
    kLookIn,
    kBindingCount
};

// Must match shaders/common.glsl, in std140 layout.
struct Params {
    int32_t frame[2];
    int32_t origin[2];
    int32_t size[2];
    int32_t out_size[2];
    int32_t red[2];
    int32_t raw_stride;
    int32_t raw_offset;
    int32_t y_stride;
    int32_t uv_stride;
    int32_t u_offset;
    int32_t v_offset;
    int32_t work[4];
    int32_t old_work[4];
    int32_t half_size;
    int32_t has_history;
    float black;
    float max_count;
    float gain[4];
    float regain[4];
    float shot[4];
    float read[4];
    float detail;
    float saturation;
    float sharpen;
    float smoothing;
    float veil[4];
    float fade;
    float limit;
    float ratio;
    float depth;
    float other_limit;
    float other_ratio;
    int32_t single;
    int32_t noisy;
    float other_shot[4];
    float other_read[4];
    float ccm[3][4];
    float tone[2][4];
    float lens[Rendering::kLensPoints][4];
    float look[HdrLook::kSteps / 4][4];
};
static_assert(sizeof(Params) == 64 + 32 + 16 + 64 + 16 + 32 + 16 + 32 + 48 + 32 +
                                        16 * Rendering::kLensPoints + 4 * HdrLook::kSteps);

#define VK_INSTANCE_FUNCTIONS(F)              \
    F(DestroyInstance)                        \
    F(EnumeratePhysicalDevices)               \
    F(EnumerateDeviceExtensionProperties)     \
    F(GetPhysicalDeviceProperties)            \
    F(GetPhysicalDeviceFeatures)              \
    F(GetPhysicalDeviceFormatProperties)      \
    F(GetPhysicalDeviceMemoryProperties)      \
    F(GetPhysicalDeviceQueueFamilyProperties) \
    F(CreateDevice)                           \
    F(GetDeviceProcAddr)

#define VK_DEVICE_FUNCTIONS(F)      \
    F(DestroyDevice)                \
    F(DeviceWaitIdle)               \
    F(GetDeviceQueue)               \
    F(CreateBuffer)                 \
    F(DestroyBuffer)                \
    F(GetBufferMemoryRequirements)  \
    F(BindBufferMemory)             \
    F(CreateImage)                  \
    F(DestroyImage)                 \
    F(GetImageMemoryRequirements)   \
    F(BindImageMemory)              \
    F(CreateImageView)              \
    F(DestroyImageView)             \
    F(AllocateMemory)               \
    F(FreeMemory)                   \
    F(MapMemory)                    \
    F(InvalidateMappedMemoryRanges) \
    F(FlushMappedMemoryRanges)      \
    F(CreateSampler)                \
    F(DestroySampler)               \
    F(CreateDescriptorSetLayout)    \
    F(DestroyDescriptorSetLayout)   \
    F(CreateDescriptorPool)         \
    F(DestroyDescriptorPool)        \
    F(AllocateDescriptorSets)       \
    F(FreeDescriptorSets)           \
    F(UpdateDescriptorSets)         \
    F(CreatePipelineLayout)         \
    F(DestroyPipelineLayout)        \
    F(CreateShaderModule)           \
    F(DestroyShaderModule)          \
    F(CreateComputePipelines)       \
    F(DestroyPipeline)              \
    F(CreateCommandPool)            \
    F(DestroyCommandPool)           \
    F(AllocateCommandBuffers)       \
    F(BeginCommandBuffer)           \
    F(EndCommandBuffer)             \
    F(CmdBindPipeline)              \
    F(CmdBindDescriptorSets)        \
    F(CmdDispatch)                  \
    F(CmdPipelineBarrier)           \
    F(CreateFence)                  \
    F(DestroyFence)                 \
    F(WaitForFences)                \
    F(ResetFences)                  \
    F(QueueSubmit)                  \
    F(GetMemoryFdPropertiesKHR)

#define CHECK_VK(call)                                                \
    do {                                                              \
        if (const VkResult result_ = (call); result_ != VK_SUCCESS) { \
            LOG(ERROR) << #call << ": " << static_cast<int>(result_); \
            return false;                                             \
        }                                                             \
    } while (0)

// A Vulkan structure with nothing but its type set.
template <typename T>
T Make(VkStructureType type) {
    T result = {};
    result.sType = type;
    return result;
}

int32_t AlignUp(int32_t value, int32_t to) {
    return (value + to - 1) / to * to;
}

uint32_t Groups(int32_t pixels, int32_t per_group) {
    return static_cast<uint32_t>((pixels + per_group - 1) / per_group);
}

// Opens the Vulkan driver itself: libvulkan does not find it from within an
// APEX of the vendor. It stays loaded, as drivers do not expect to be unloaded.
const hwvulkan_device_t* OpenDriver() {
    static const hwvulkan_device_t* const driver = []() -> const hwvulkan_device_t* {
#ifdef __LP64__
        const std::string directory = "/vendor/lib64/hw/";
#else
        const std::string directory = "/vendor/lib/hw/";
#endif
        const std::string name = ::android::base::GetProperty("ro.hardware.vulkan", "");
        if (name.empty()) {
            LOG(INFO) << "no Vulkan driver";
            return nullptr;
        }
        const std::string path = directory + "vulkan." + name + ".so";
        void* library = android_load_sphal_library(path.c_str(), RTLD_NOW | RTLD_LOCAL);
        if (library == nullptr) {
            LOG(ERROR) << path << ": " << dlerror();
            return nullptr;
        }
        const auto* module =
                static_cast<const hw_module_t*>(dlsym(library, HAL_MODULE_INFO_SYM_AS_STR));
        hw_device_t* device = nullptr;
        if (module == nullptr || module->methods->open(module, HWVULKAN_DEVICE_0, &device) != 0) {
            LOG(ERROR) << path << ": can not be opened";
            return nullptr;
        }
        return reinterpret_cast<const hwvulkan_device_t*>(device);
    }();
    return driver;
}

class VulkanIsp : public GpuIsp {
  public:
    ~VulkanIsp() override {
        if (loaded_) {
            vkDeviceWaitIdle(device_);
            ReleaseInputs();
            for (Image* image : Images()) DestroyImage(image);
            vkDestroyBuffer(device_, params_buffer_, nullptr);
            vkFreeMemory(device_, params_memory_, nullptr);
            for (auto& output : outputs_) DestroyOutput(&output);
            DestroyOutput(&exchange_);
            for (auto& pass : passes_) vkDestroyPipeline(device_, pass, nullptr);
            vkDestroyPipelineLayout(device_, pipeline_layout_, nullptr);
            vkDestroyDescriptorPool(device_, descriptor_pool_, nullptr);
            for (auto& layout : set_layouts_)
                vkDestroyDescriptorSetLayout(device_, layout, nullptr);
            vkDestroySampler(device_, sampler_, nullptr);
            vkDestroyCommandPool(device_, command_pool_, nullptr);
            vkDestroyFence(device_, fence_, nullptr);
            vkDestroyDevice(device_, nullptr);
        }
        if (instance_ != VK_NULL_HANDLE && vkDestroyInstance != nullptr) {
            vkDestroyInstance(instance_, nullptr);
        }
    }

    bool Init() { return CreateDevice() && CreatePipelines(); }

    bool Submit(const Job& job) override {
        submitted_ = false;
        can_start_hdr_ = false;
        const Layout layout(job);
        const Size& developed = layout.developed;
        if (!EnsureImages(job.frame, layout.direct ? Size{2, 2} : developed)) return false;
        Output* const output = FreeOutput(layout.size());
        if (output == nullptr) return false;
        const VkDescriptorSet sets[] = {InputSet(job), output->set, image_sets_[turn_]};
        if (sets[0] == VK_NULL_HANDLE) return false;

        FillParams(job, layout);
        if (!Begin()) return false;
        vkCmdBindDescriptorSets(commands_, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_layout_, 0,
                                std::size(sets), sets, 0, nullptr);
        if (job.budget_ms > 0.0 &&
            (job.budget_ms != budget_ms_ || !(job.output == limited_size_))) {
            const double pixels = static_cast<double>(developed.width) * developed.height *
                                  (job.half ? 4 : 1);
            effort_ = FirstEffort(pixels, job.budget_ms);
            late_frames_ = -kFirstFrames;
            budget_ms_ = job.budget_ms;
            limited_size_ = job.output;
        }
        const int effort = job.budget_ms > 0.0 ? effort_ : kMaxEffort;
        params_->fade = FadeColor(job, effort);
        params_->noisy = effort == kMaxEffort && job.rendering->max_frames >= kNoisyFrames;
        RecordDenoising(effort);
        RecordOutput(job, layout, effort == 1 ? kDevelopTemporal : kDevelop,
                     effort == 1 ? kDirectTemporal : kDirect);
        if (!End()) return false;
        submitted_ = true;
        submit_time_ = std::chrono::steady_clock::now();
        limited_ = job.budget_ms > 0.0;
        // What was denoised now is the history of the next frame.
        history_gains_ = job.gains;
        history_sensitivity_ = job.sensitivity;
        std::copy(std::begin(params_->work), std::end(params_->work), old_work_.begin());
        has_history_ = effort > 0;
        turn_ ^= 1;
        result_ = MakeResult(*output, job, layout);
        // For HDR.
        reference_ = job;
        reference_rendering_ = *job.rendering;
        reference_.rendering = &reference_rendering_;
        can_start_hdr_ = effort > 0;
        return true;
    }

    bool Finish(I420Image* out) override {
        if (!submitted_) return false;
        submitted_ = false;
        if (!Wait()) return false;
        if (limited_) AdjustEffort(budget_ms_);
        return Lend(out);
    }

    bool StartHdr() override {
        if (!PrepareHdr(false)) return false;
        hdr_reference_ = ExposureOf(reference_, reference_, 1.0);
        FillHdrParams();
        if (!Begin()) return false;
        BindImages(hdr_set_);
        StartWriting(merged_);
        StartWriting(worth_);
        DispatchWork(kMergeStart);
        return End() && Wait();
    }

    bool StartHdr(const Job& job, double ratio) override {
        if (ratio <= 0.0 || !(job.frame == reference_.frame) || !PrepareHdr(true)) return false;
        const VkDescriptorSet input = InputSet(job);
        if (input == VK_NULL_HANDLE) return false;
        hdr_reference_ = ExposureOf(reference_, job, ratio);
        FillHdrParams();
        SetRaw(job);
        if (!Begin()) return false;
        BindImages(base_set_);
        Bind(0, input);
        UnpackExposure(kUnpackExposure, base_);
        BindImages(hdr_set_);
        StartWriting(merged_);
        StartWriting(worth_);
        DispatchWork(kMergeStart);
        if (!End() || !Wait()) return false;

        // What was denoised has a lot less noise.
        FillHdrParams();
        SetFrame(ExposureOf(reference_, reference_, 1.0));
        std::copy(old_work_.begin(), old_work_.end(), params_->old_work);
        if (!Begin()) return false;
        BindImages(image_sets_[turn_]);
        UnpackExposure(kUnpackDenoised, mosaic_);
        BindImages(hdr_set_);
        AddExposure(kMergeAddDenoised);
        return End() && Wait();
    }

    bool MergeHdr(const Job& job, double ratio) override {
        if (!can_start_hdr_ || submitted_ || !(job.frame == reference_.frame) || ratio <= 0.0) {
            return false;
        }
        const VkDescriptorSet input = InputSet(job);
        if (input == VK_NULL_HANDLE) return false;
        FillHdrParams();
        SetFrame(ExposureOf(reference_, job, ratio));
        SetRaw(job);
        if (!Begin()) return false;
        BindImages(hdr_set_);
        Bind(0, input);
        UnpackExposure(kUnpackExposure, mosaic_);
        AddExposure(kMergeAdd);
        return End() && Wait();
    }

    bool MeasureHdr(HdrLight* light) override {
        if (!can_start_hdr_ || submitted_) return false;
        FillHdrParams();
        light->size = SmallWork();
        const size_t count = static_cast<size_t>(light->size.Area());
        // Room for the answer.
        if (!EnsureOutput(&exchange_, count * sizeof(HdrLook().around[0]))) return false;
        if (!Begin()) return false;
        BindImages(hdr_set_);
        Bind(1, exchange_.set);
        ContinueWriting(merged_);
        ContinueWriting(worth_);
        StartWriting(small_merged_);
        DispatchWork(kMergeMeasure);
        StopWriting(small_merged_);
        BarrierToHost();
        if (!End() || !Wait() || !Invalidate(exchange_)) return false;
        light->values.resize(count);
        memcpy(light->values.data(), exchange_.data, count * sizeof(float));
        return true;
    }

    bool FinishHdr(const HdrLook& look, I420Image* out) override {
        if (!can_start_hdr_ || submitted_) return false;
        const Layout layout(reference_);
        Output* const output = FreeOutput(layout.size());
        if (output == nullptr) return false;
        FillHdrParams();
        const Size small = SmallWork();
        const size_t bytes = look.around.size() * sizeof(look.around[0]);
        if (!(look.size == small) || look.around.size() != static_cast<size_t>(small.Area()) ||
            exchange_.data == nullptr || exchange_.size < bytes) {
            LOG(ERROR) << "the look is not that of the image";
            return false;
        }
        memcpy(exchange_.data, look.around.data(), bytes);
        if (!exchange_.coherent) {
            const VkMappedMemoryRange range = WholeRange(exchange_);
            CHECK_VK(vkFlushMappedMemoryRanges(device_, 1, &range));
        }
        for (int i = 0; i < HdrLook::kSteps; ++i) params_->look[i / 4][i % 4] = look.gain[i];

        if (!Begin()) return false;
        BindImages(hdr_set_);
        Bind(0, exchange_.set);
        Bind(1, output->set);
        StartWriting(look_);
        Dispatch(kLook, Groups(small.width, 8), Groups(small.height, 8));
        StopWriting(look_);
        StopWriting(merged_);
        StopWriting(worth_);
        StartWriting(mosaic_);
        DispatchWork(kSpatialHdr);
        StopWriting(mosaic_);
        RecordOutput(reference_, layout, kDevelopHdr, kDirectHdr);
        if (!End() || !Wait()) return false;
        result_ = MakeResult(*output, reference_, layout);
        return Lend(out);
    }

    void ReleaseBuffers() override {
        if (submitted_) {
            vkDeviceWaitIdle(device_);
            vkResetFences(device_, 1, &fence_);
            submitted_ = false;
        }
        ReleaseInputs();
        has_history_ = false;
        can_start_hdr_ = false;
    }

  private:
    // Where everything goes in the output of a job.
    struct Layout {
        explicit Layout(const Job& job)
            : developed(job.half ? Size{job.region.width / 2, job.region.height / 2}
                                 : Size{job.region.width, job.region.height}),
              direct(!job.half && job.output == developed),
              y_stride(AlignUp(job.output.width, 64)),
              uv_stride(y_stride / 2) {
            const int32_t rows = AlignUp(job.output.height, 2);
            y_size = static_cast<size_t>(y_stride) * rows;
            uv_size = static_cast<size_t>(uv_stride) * (rows / 2);
        }
        size_t size() const { return y_size + 2 * uv_size + I420Image::kSlack; }

        const Size developed;
        // Without scaling, the image in between is not needed.
        const bool direct;
        const int32_t y_stride;
        const int32_t uv_stride;
        size_t y_size;
        size_t uv_size;
    };

    // How thorough to denoise: with the full spatial pass, a light one, none, or
    // not even with the temporal pass.
    static constexpr int kMaxEffort = 3;
    // This many more slow frames than fast ones, to do less.
    static constexpr int kSlowFrames = 6;
    static constexpr int kFirstFrames = 20;
    // Beyond this share of the budget, a step less is not enough.
    static constexpr double kMuchTooSlow = 1.4;
    // Noise after denoising with an effort, about, and how much brighter than it
    // what has a colour is.
    static constexpr double kNoiseLeft[] = {1.0, 0.45, 0.25, 0.2};
    static constexpr double kFadeSigmas = 3.0;
    // About what the full effort takes on an Adreno 650 while it also has to
    // draw the preview. Only a start, so that a stream does not begin with the
    // slow frames that it takes to find out.
    static constexpr double kMsPerPixel = 1.9e-6;

    static int FirstEffort(double pixels, double budget_ms) {
        const double estimate = pixels * kMsPerPixel;
        return estimate <= budget_ms                  ? kMaxEffort
               : estimate <= kMuchTooSlow * budget_ms ? kMaxEffort - 1
                                                      : LeastEffort(budget_ms);
    }

    // At up to 60 fps there is always time for the temporal pass.
    static int LeastEffort(double budget_ms) { return budget_ms < kShortBudgetMs ? 0 : 1; }
    static constexpr double kShortBudgetMs = 10.0;

    // Less when frames take too long. Not more again, as switching is visible.
    void AdjustEffort(double budget_ms) {
        const double elapsed = std::chrono::duration<double, std::milli>(
                                       std::chrono::steady_clock::now() - submit_time_)
                                       .count();
        // The first ones of a stream are slow whatever the effort.
        if (late_frames_ < 0) {
            ++late_frames_;
            return;
        }
        late_frames_ = std::max(late_frames_ + (elapsed > budget_ms ? 1 : -1), 0);
        if (late_frames_ < kSlowFrames || effort_ <= LeastEffort(budget_ms)) return;
        late_frames_ = 0;
        // Much too long: right away as little as there is.
        effort_ = elapsed > kMuchTooSlow * budget_ms ? LeastEffort(budget_ms) : effort_ - 1;
        LOG(INFO) << "GPU: " << elapsed << " of " << budget_ms << " ms, effort " << effort_;
    }

    struct Image {
        Size size;
        VkImage image = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        VkImageView view = VK_NULL_HANDLE;
    };
    struct Output {
        size_t size = 0;
        VkBuffer buffer = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        uint8_t* data = nullptr;
        bool coherent = false;
        VkDescriptorSet set = VK_NULL_HANDLE;
        // Shared with the images that refer to it.
        std::shared_ptr<const int> lease = std::make_shared<const int>(0);
    };
    struct Input {
        VkBuffer buffer = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        VkDescriptorSet set = VK_NULL_HANDLE;
    };
    struct Result {
        const Output* output;
        uint8_t* y;
        uint8_t* u;
        uint8_t* v;
        int32_t y_stride;
        int32_t uv_stride;
        Size size;
    };

    std::array<Image*, 16> Images() {
        return {&mosaic_,    &developed_,    &denoised_[0], &denoised_[1], &count_[0], &count_[1],
                &small_new_, &small_[0],     &small_[1],    &motion_,      &lens_,     &merged_,
                &worth_,     &small_merged_, &look_,        &base_};
    }

    static int ColorOf(const BayerFormat& bayer, int position) {
        const BayerColor color = bayer.pattern[position];
        return color == BayerColor::kRed ? 0 : color == BayerColor::kBlue ? 2 : 1;
    }

    bool EnsureImages(Size frame, Size developed) {
        const Size blocks = {frame.width / 2, frame.height / 2};
        const auto divide = [](Size size, int32_t by) {
            return Size{(size.width + by - 1) / by, (size.height + by - 1) / by};
        };
        const Size small = divide(blocks, kSmall);
        Size tiles = divide(blocks, kSmall * kTile);
        // For what level.comp puts there.
        tiles.width = std::max(tiles.width, 2);
        ++tiles.height;
        bool changed = false;
        // Exactly this size: the last row of `motion_` has a meaning, and the
        // frame only changes with the mode.
        const auto exact = [&](Image* image, VkFormat format, Size size) {
            if (image->view != VK_NULL_HANDLE && image->size == size) return true;
            changed = true;
            DestroyImage(image);
            return EnsureImage(image, format, size);
        };
        if (!exact(&mosaic_, kMosaicFormat, blocks) ||
            !exact(&denoised_[0], kMosaicFormat, blocks) ||
            !exact(&denoised_[1], kMosaicFormat, blocks) ||
            !exact(&count_[0], kCountFormat, blocks) || !exact(&count_[1], kCountFormat, blocks) ||
            !exact(&small_new_, kSmallFormat, small) || !exact(&small_[0], kMosaicFormat, small) ||
            !exact(&small_[1], kMosaicFormat, small) || !exact(&motion_, kMosaicFormat, tiles) ||
            !exact(&lens_, kMosaicFormat, {Rendering::kLensWidth, Rendering::kLensHeight})) {
            return false;
        }
        if (changed) has_history_ = false;
        // Zooming changes this one a lot.
        if (developed_.view == VK_NULL_HANDLE || !developed_.size.Contains(developed)) {
            changed = true;
            if (!EnsureImage(&developed_, kDevelopedFormat, developed)) return false;
        }
        if (changed) WriteImageSets();
        return true;
    }

    // One set of descriptors for every other frame, as history alternates.
    void WriteImageSets() {
        for (int turn = 0; turn < 2; ++turn) {
            const Image* const images[kBindingCount] = {nullptr,
                                                        &mosaic_,
                                                        &mosaic_,
                                                        &denoised_[turn],
                                                        &denoised_[turn],
                                                        &denoised_[turn ^ 1],
                                                        &count_[turn],
                                                        &count_[turn ^ 1],
                                                        &small_new_,
                                                        &small_new_,
                                                        &small_[turn],
                                                        &small_[turn],
                                                        &small_[turn ^ 1],
                                                        &motion_,
                                                        &motion_,
                                                        &lens_,
                                                        &lens_,
                                                        &count_[turn],
                                                        &developed_,
                                                        &developed_};
            WriteSet(image_sets_[turn], images);
        }
    }

    // How a frame for an HDR image shows light, in the brightness of the last job.
    struct Exposure {
        float ratio;
        float limit;
        float black;
        std::array<float, 4> gain;
        std::array<float, 4> shot;
        std::array<float, 4> read;
    };

    // `job` got 1 / `ratio` of the light that `like` did.
    static Exposure ExposureOf(const Job& like, const Job& job, double ratio) {
        Exposure result;
        const auto& gains = like.gains;
        result.ratio = static_cast<float>(ratio);
        // The least that is too bright for one of the colours.
        result.limit =
                &job == &like
                        ? 1.0f
                        : static_cast<float>(ratio * std::min({gains[0], gains[1], gains[2]}));
        result.black = static_cast<float>(job.black);
        for (int i = 0; i < 4; ++i) {
            const double gain = ratio * gains[ColorOf(like.bayer, i)] / (job.white - job.black);
            result.gain[i] = static_cast<float>(gain);
            result.shot[i] = static_cast<float>(job.rendering->noise_shot * gain);
            result.read[i] = static_cast<float>(job.rendering->noise_read * gain * gain);
        }
        return result;
    }

    // The frame that the next passes are about.
    void SetFrame(const Exposure& exposure) {
        Params& p = *params_;
        p.ratio = exposure.ratio;
        p.limit = exposure.limit;
        p.black = exposure.black;
        std::copy(exposure.gain.begin(), exposure.gain.end(), p.gain);
        std::copy(exposure.shot.begin(), exposure.shot.end(), p.shot);
        std::copy(exposure.read.begin(), exposure.read.end(), p.read);
    }

    void SetRaw(const Job& job) {
        Params& p = *params_;
        p.raw_stride = static_cast<int32_t>(job.stride);
        p.raw_offset = static_cast<int32_t>(job.offset);
        const int32_t blocks[] = {job.frame.width / 2, job.frame.height / 2};
        for (int i = 0; i < 2; ++i) {
            p.old_work[i] = std::max(p.work[i] - kHdrMargin, 0);
            p.old_work[i + 2] = std::min(p.work[i + 2] + kHdrMargin, blocks[i]);
        }
    }

    // About the reference, until SetFrame().
    void FillHdrParams() {
        FillParams(reference_, Layout(reference_));
        SetFrame(hdr_reference_);
        Params& p = *params_;
        p.single = hdr_single_;
        p.other_ratio = hdr_reference_.ratio;
        p.other_limit = hdr_reference_.limit;
        std::copy(std::begin(p.shot), std::end(p.shot), p.other_shot);
        std::copy(std::begin(p.read), std::end(p.read), p.other_read);
    }

    // `single` when a frame of its own is the reference.
    bool PrepareHdr(bool single) {
        if (!can_start_hdr_ || submitted_) return false;
        const Size blocks = {reference_.frame.width / 2, reference_.frame.height / 2};
        const Size& small = small_new_.size;
        // The parts of the last job that are still needed are not written meanwhile:
        // they also are the history of the next one.
        if (!EnsureImage(&merged_, kMosaicFormat, blocks) ||
            !EnsureImage(&worth_, kSmallFormat, blocks) ||
            !EnsureImage(&small_merged_, kMosaicFormat, small) ||
            !EnsureImage(&look_, kMosaicFormat, small) ||
            (single && !EnsureImage(&base_, kMosaicFormat, blocks))) {
            return false;
        }
        hdr_single_ = single;
        WriteHdrSet();
        return true;
    }

    void UnpackExposure(Pass pass, const Image& to) {
        const auto& work = params_->old_work;
        StartWriting(to);
        StartWriting(small_new_);
        Dispatch(pass, Groups(work[2] - work[0], 32), Groups(work[3] - work[1], 8));
        StopWriting(to);
        StopWriting(small_new_);
    }

    // Merges what was unpacked to `mosaic_`.
    void AddExposure(Pass pass) {
        StartWriting(motion_);
        FindMotion(kMotionExposure, kLevelExposure);
        StopWriting(motion_);
        ContinueWriting(merged_);
        ContinueWriting(worth_);
        DispatchWork(pass);
    }

    // The history is the reference, a new frame one of another exposure, and what is
    // denoised after that the merged image.
    void WriteHdrSet() {
        const int last = turn_ ^ 1;
        const Image* images[kBindingCount] = {};
        images[kMosaicOut] = images[kMosaicIn] = &mosaic_;
        images[kDenoisedIn] = &merged_;
        images[kHistoryIn] = hdr_single_ ? &base_ : &denoised_[last];
        images[kOldCountIn] = &count_[last];
        images[kSmallNewOut] = images[kSmallNewIn] = &small_new_;
        images[kSmallDenoisedOut] = images[kSmallDenoisedIn] = &small_merged_;
        images[kSmallHistoryIn] = &small_[last];
        images[kMotionOut] = images[kMotionIn] = &motion_;
        images[kLensOut] = images[kLensIn] = &lens_;
        images[kCountIn] = &worth_;
        images[kDevelopedOut] = images[kDevelopedIn] = &developed_;
        images[kMerged] = &merged_;
        images[kWorth] = &worth_;
        images[kLookOut] = images[kLookIn] = &look_;
        WriteSet(hdr_set_, images);
        if (!hdr_single_) return;
        images[kMosaicOut] = &base_;
        images[kMosaicIn] = nullptr;
        WriteSet(base_set_, images);
    }

    // Leaves out those that are null.
    void WriteSet(VkDescriptorSet set, const Image* const (&images)[kBindingCount]) {
        std::array<VkDescriptorImageInfo, kBindingCount> infos;
        std::vector<VkWriteDescriptorSet> writes;
        const VkDescriptorBufferInfo params = {params_buffer_, 0, sizeof(Params)};
        for (uint32_t binding = 0; binding < kBindingCount; ++binding) {
            auto write = Make<VkWriteDescriptorSet>(VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET);
            write.dstSet = set;
            write.dstBinding = binding;
            write.descriptorCount = 1;
            write.descriptorType = kImageTypes[binding];
            if (binding == kParamsBinding) {
                write.pBufferInfo = &params;
            } else if (images[binding] != nullptr) {
                infos[binding] = {sampler_, images[binding]->view, VK_IMAGE_LAYOUT_GENERAL};
                write.pImageInfo = &infos[binding];
            } else {
                continue;
            }
            writes.push_back(write);
        }
        vkUpdateDescriptorSets(device_, writes.size(), writes.data(), 0, nullptr);
    }

    void FillParams(const Job& job, const Layout& layout) {
        Params& p = *params_;
        p.frame[0] = job.frame.width;
        p.frame[1] = job.frame.height;
        p.origin[0] = job.region.x;
        p.origin[1] = job.region.y;
        p.size[0] = layout.developed.width;
        p.size[1] = layout.developed.height;
        p.out_size[0] = job.output.width;
        p.out_size[1] = job.output.height;
        for (int i = 0; i < 4; ++i) {
            if (job.bayer.pattern[i] == BayerColor::kRed) {
                p.red[0] = i % 2;
                p.red[1] = i / 2;
            }
        }
        p.raw_stride = static_cast<int32_t>(job.stride);
        p.raw_offset = static_cast<int32_t>(job.offset);
        p.y_stride = layout.y_stride;
        p.uv_stride = layout.uv_stride;
        p.u_offset = static_cast<int32_t>(layout.y_size);
        p.v_offset = static_cast<int32_t>(layout.y_size + layout.uv_size);
        p.limit = p.other_limit = 1.0f;
        p.ratio = p.other_ratio = 1.0f;
        // Whole pixels of the small images.
        const int32_t blocks[] = {job.frame.width / 2, job.frame.height / 2};
        const int32_t from[] = {job.region.x / 2, job.region.y / 2};
        const int32_t to[] = {(job.region.x + job.region.width + 1) / 2,
                              (job.region.y + job.region.height + 1) / 2};
        for (int i = 0; i < 2; ++i) {
            p.work[i] = std::max(from[i] - kMargin, 0) / kSmall * kSmall;
            p.work[i + 2] = std::min(AlignUp(to[i] + kMargin, kSmall), blocks[i]);
        }
        std::copy(old_work_.begin(), old_work_.end(), p.old_work);
        const Rendering& look = *job.rendering;
        p.half_size = job.half;
        p.has_history = has_history_;
        p.black = static_cast<float>(job.black);
        p.max_count = static_cast<float>(std::clamp(look.max_frames, 1, 250));
        const double range = job.white - job.black;
        // Only the exposure and the gains; the rest is up to level.comp.
        const double brighter = job.sensitivity > 0.0 && history_sensitivity_ > 0.0
                                        ? job.sensitivity / history_sensitivity_
                                        : 1.0;
        for (int i = 0; i < 4; ++i) {
            const int color = ColorOf(job.bayer, i);
            const double gain = job.gains[color] / range;
            p.gain[i] = static_cast<float>(gain);
            p.regain[i] =
                    static_cast<float>(has_history_ ? brighter * job.gains[color] /
                                                              std::max(history_gains_[color], 1e-3)
                                                    : 1.0);
            p.shot[i] = static_cast<float>(look.noise_shot * gain);
            p.read[i] = static_cast<float>(look.noise_read * gain * gain);
            for (int k = 0; k < Rendering::kLensPoints; ++k) p.lens[k][i] = look.lens[k][color];
        }
        p.detail = static_cast<float>(job.detail);
        p.saturation = static_cast<float>(job.saturation);
        p.depth = look.depth;
        p.sharpen = look.sharpen;
        p.smoothing = look.smoothing;
        // White stays white.
        const double open = 1.0 / (1.0 - std::max({job.veil[0], job.veil[1], job.veil[2], 0.0}));
        for (int i = 0; i < 3; ++i) p.veil[i] = static_cast<float>(job.veil[i] * open);
        p.veil[3] = static_cast<float>(open);
        for (int i = 0; i < 9; ++i) p.ccm[i / 3][i % 3] = static_cast<float>(look.ccm[i]);
        for (int i = 0; i < 7; ++i) p.tone[i / 4][i % 4] = static_cast<float>(look.tone[i]);
    }

    // One over the brightness from which on colour is more than noise, in linear
    // light.
    static float FadeColor(const Job& job, int effort) {
        const double gain = job.gains[1] / (job.white - job.black);
        const double left = kNoiseLeft[effort] * kNoiseLeft[effort] * kFadeSigmas * kFadeSigmas;
        const double shot = left * job.rendering->noise_shot * gain;
        const double read = left * job.rendering->noise_read * gain * gain;
        // Where it is this many times the noise.
        const double from = (shot + std::sqrt(shot * shot + 4.0 * read)) / 2.0;
        return static_cast<float>(1.0 / std::clamp(from, 1e-3, 1.0));
    }

    // From the raw frame to the denoised mosaic.
    void RecordDenoising(int effort) {
        const auto& work = params_->work;
        const int32_t width = work[2] - work[0], height = work[3] - work[1];
        StartWriting(lens_);
        Dispatch(kPrepare, 1, Rendering::kLensHeight);
        StopWriting(lens_);
        StartWriting(mosaic_);
        StartWriting(small_new_);
        Dispatch(kUnpack, Groups(width, 32), Groups(height, 8));
        StopWriting(mosaic_);
        StopWriting(small_new_);
        if (effort == 0) return;
        StartWriting(motion_);
        if (has_history_) {
            if (params_->noisy != 0) {
                Dispatch(kFar, std::min(kFarTiles.width, motion_.size.width),
                         std::min(kFarTiles.height, motion_.size.height - 1));
                BarrierToMotion();
                Dispatch(kFarLevel, 1, 1);
                BarrierToMotion();
            }
            FindMotion(params_->noisy != 0 ? kMotionNoisy : kMotion, kLevel);
        }
        StopWriting(motion_);
        StartWriting(denoised_[turn_]);
        StartWriting(count_[turn_]);
        StartWriting(small_[turn_]);
        Dispatch(params_->noisy != 0 ? kTemporalNoisy : kTemporal, Groups(width, 8),
                 Groups(height, 8));
        StopWriting(denoised_[turn_]);
        StopWriting(count_[turn_]);
        StopWriting(small_[turn_]);
        if (effort == 1) return;
        // All of it has been read.
        StartWriting(mosaic_);
        Dispatch(effort == 2 ? kSpatialLight : kSpatial, Groups(width, 8), Groups(height, 8));
        StopWriting(mosaic_);
    }

    // From the denoised mosaic, or what is left when the last pass was left out, to the
    // output: with `develop` and scaling, or `direct`.
    void RecordOutput(const Job& job, const Layout& layout, Pass develop, Pass direct) {
        const Size& developed = layout.developed;
        Pass last = direct;
        if (!layout.direct) {
            StartWriting(developed_);
            Dispatch(develop, Groups(developed.width, job.half ? 8 : 32),
                     Groups(developed.height, job.half ? 8 : 16));
            StopWriting(developed_);
            // A single read per pixel is enough for sizes this close, such as 4032
            // to 3840, and takes half the time.
            const bool reduce = job.output.width * 8 < developed.width * 7;
            last = job.output == developed ? kScaleCopy : reduce ? kScaleReduce : kScaleEnlarge;
        }
        Dispatch(last, Groups(job.output.width, 64), Groups(job.output.height, 16));
        BarrierToHost();
    }

    bool Begin() {
        auto begin = Make<VkCommandBufferBeginInfo>(VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO);
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        CHECK_VK(vkBeginCommandBuffer(commands_, &begin));
        return true;
    }

    // Starts what was recorded.
    bool End() {
        CHECK_VK(vkEndCommandBuffer(commands_));
        auto submit = Make<VkSubmitInfo>(VK_STRUCTURE_TYPE_SUBMIT_INFO);
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &commands_;
        CHECK_VK(vkQueueSubmit(queue_, 1, &submit, fence_));
        return true;
    }

    bool Wait() {
        CHECK_VK(vkWaitForFences(device_, 1, &fence_, VK_TRUE, kTimeoutNs));
        CHECK_VK(vkResetFences(device_, 1, &fence_));
        return true;
    }

    // Lends `result_` to `out`.
    bool Lend(I420Image* out) {
        if (!Invalidate(*result_.output)) return false;
        out->Borrow(result_.y, result_.u, result_.v, result_.y_stride, result_.uv_stride,
                    result_.size, result_.output->lease);
        return true;
    }

    static Result MakeResult(const Output& output, const Job& job, const Layout& layout) {
        uint8_t* const u = output.data + layout.y_size;
        return {&output,         output.data,      u,         u + layout.uv_size,
                layout.y_stride, layout.uv_stride, job.output};
    }

    // Pixels of the small images that are in use.
    Size SmallWork() const {
        const auto& work = params_->work;
        return {static_cast<int32_t>(Groups(work[2] - work[0], kSmall)),
                static_cast<int32_t>(Groups(work[3] - work[1], kSmall))};
    }

    bool CreateDevice() {
        const hwvulkan_device_t* driver = OpenDriver();
        if (driver == nullptr) return false;
        const auto get = driver->GetInstanceProcAddr;
        auto application = Make<VkApplicationInfo>(VK_STRUCTURE_TYPE_APPLICATION_INFO);
        application.pApplicationName = "camera";
        application.apiVersion = VK_API_VERSION_1_1;
        auto info = Make<VkInstanceCreateInfo>(VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO);
        info.pApplicationInfo = &application;
        CHECK_VK(driver->CreateInstance(&info, nullptr, &instance_));
#define LOAD(name)                                                         \
    vk##name = reinterpret_cast<PFN_vk##name>(get(instance_, "vk" #name)); \
    if (vk##name == nullptr) {                                             \
        LOG(ERROR) << "no vk" #name;                                       \
        return false;                                                      \
    }
        VK_INSTANCE_FUNCTIONS(LOAD)
#undef LOAD

        uint32_t count = 0;
        CHECK_VK(vkEnumeratePhysicalDevices(instance_, &count, nullptr));
        std::vector<VkPhysicalDevice> devices(count);
        CHECK_VK(vkEnumeratePhysicalDevices(instance_, &count, devices.data()));
        for (const VkPhysicalDevice device : devices) {
            if (Suitable(device)) {
                physical_device_ = device;
                break;
            }
        }
        if (physical_device_ == VK_NULL_HANDLE) {
            LOG(INFO) << "none of " << count << " Vulkan devices is suitable";
            return false;
        }

        const float priority = 1.0f;
        auto queue = Make<VkDeviceQueueCreateInfo>(VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO);
        queue.queueFamilyIndex = queue_family_;
        queue.queueCount = 1;
        queue.pQueuePriorities = &priority;
        VkPhysicalDeviceFeatures features = {};
        features.shaderStorageImageExtendedFormats = VK_TRUE;
        auto device = Make<VkDeviceCreateInfo>(VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO);
        device.queueCreateInfoCount = 1;
        device.pQueueCreateInfos = &queue;
        device.enabledExtensionCount = kExtensions.size();
        device.ppEnabledExtensionNames = kExtensions.data();
        device.pEnabledFeatures = &features;
        CHECK_VK(vkCreateDevice(physical_device_, &device, nullptr, &device_));
#define LOAD(name)                                                                       \
    vk##name = reinterpret_cast<PFN_vk##name>(vkGetDeviceProcAddr(device_, "vk" #name)); \
    if (vk##name == nullptr) {                                                           \
        LOG(ERROR) << "no vk" #name;                                                     \
        return false;                                                                    \
    }
        VK_DEVICE_FUNCTIONS(LOAD)
#undef LOAD
        loaded_ = true;
        vkGetDeviceQueue(device_, queue_family_, 0, &queue_);
        vkGetPhysicalDeviceMemoryProperties(physical_device_, &memory_);

        VkPhysicalDeviceProperties properties;
        vkGetPhysicalDeviceProperties(physical_device_, &properties);
        LOG(INFO) << "using " << properties.deviceName;
        return true;
    }

    // A real GPU that has the formats and extensions; sets `queue_family_`.
    bool Suitable(VkPhysicalDevice device) {
        VkPhysicalDeviceProperties properties;
        vkGetPhysicalDeviceProperties(device, &properties);
        if (properties.deviceType == VK_PHYSICAL_DEVICE_TYPE_CPU ||
            properties.apiVersion < VK_API_VERSION_1_1) {
            return false;
        }
        VkPhysicalDeviceFeatures features;
        vkGetPhysicalDeviceFeatures(device, &features);
        if (!features.shaderStorageImageExtendedFormats) return false;
        constexpr VkFormatFeatureFlags kNeeded = VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT |
                                                 VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT |
                                                 VK_FORMAT_FEATURE_SAMPLED_IMAGE_FILTER_LINEAR_BIT;
        for (const VkFormat format :
             {kMosaicFormat, kDevelopedFormat, kSmallFormat, kCountFormat}) {
            VkFormatProperties supported;
            vkGetPhysicalDeviceFormatProperties(device, format, &supported);
            if ((supported.optimalTilingFeatures & kNeeded) != kNeeded) return false;
        }

        uint32_t count = 0;
        vkEnumerateDeviceExtensionProperties(device, nullptr, &count, nullptr);
        std::vector<VkExtensionProperties> extensions(count);
        vkEnumerateDeviceExtensionProperties(device, nullptr, &count, extensions.data());
        for (const char* wanted : kExtensions) {
            if (std::none_of(extensions.begin(), extensions.end(), [&](const auto& extension) {
                    return strcmp(extension.extensionName, wanted) == 0;
                })) {
                return false;
            }
        }

        vkGetPhysicalDeviceQueueFamilyProperties(device, &count, nullptr);
        std::vector<VkQueueFamilyProperties> families(count);
        vkGetPhysicalDeviceQueueFamilyProperties(device, &count, families.data());
        for (uint32_t i = 0; i < count; ++i) {
            if (families[i].queueFlags & VK_QUEUE_COMPUTE_BIT) {
                queue_family_ = i;
                return true;
            }
        }
        return false;
    }

    bool CreatePipelines() {
        auto sampler = Make<VkSamplerCreateInfo>(VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO);
        sampler.magFilter = VK_FILTER_LINEAR;
        sampler.minFilter = VK_FILTER_LINEAR;
        sampler.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        sampler.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        sampler.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        CHECK_VK(vkCreateSampler(device_, &sampler, nullptr, &sampler_));

        // All passes share the sets: the raw frame; the output; everything else.
        std::vector<VkDescriptorSetLayoutBinding> bindings;
        for (uint32_t binding = 0; binding < kBindingCount; ++binding) {
            bindings.push_back(
                    {binding, kImageTypes[binding], 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr});
        }
        const VkDescriptorSetLayoutBinding buffer_binding = {
                0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 1, VK_SHADER_STAGE_COMPUTE_BIT, nullptr};
        auto layout_info = Make<VkDescriptorSetLayoutCreateInfo>(
                VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO);
        for (size_t i = 0; i < set_layouts_.size(); ++i) {
            const bool images = i == 2;
            layout_info.bindingCount = images ? kBindingCount : 1;
            layout_info.pBindings = images ? bindings.data() : &buffer_binding;
            CHECK_VK(vkCreateDescriptorSetLayout(device_, &layout_info, nullptr, &set_layouts_[i]));
        }
        const VkDescriptorPoolSize sizes[] = {
                {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kMaxInputs + kOutputs + 1},
                {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 4},
                {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 4 * kBindingCount},
                {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 4 * kBindingCount}};
        auto pool = Make<VkDescriptorPoolCreateInfo>(VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO);
        pool.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
        pool.maxSets = kMaxInputs + kOutputs + kExtraSets;
        pool.poolSizeCount = std::size(sizes);
        pool.pPoolSizes = sizes;
        CHECK_VK(vkCreateDescriptorPool(device_, &pool, nullptr, &descriptor_pool_));

        for (auto& set : image_sets_) {
            if (!AllocateSet(set_layouts_[2], &set)) return false;
        }
        if (!AllocateSet(set_layouts_[2], &hdr_set_) || !AllocateSet(set_layouts_[2], &base_set_)) {
            return false;
        }
        if (!CreateParams()) return false;

        auto layout =
                Make<VkPipelineLayoutCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO);
        layout.setLayoutCount = set_layouts_.size();
        layout.pSetLayouts = set_layouts_.data();
        CHECK_VK(vkCreatePipelineLayout(device_, &layout, nullptr, &pipeline_layout_));

        // Compiling them one after the other would delay the first frame.
        std::atomic<bool> failed = false;
        WorkerPool workers;
        workers.Run(kPassCount, [&](int pass) {
            if (!CreatePass(pass)) failed = true;
        });
        if (failed) return false;

        auto commands = Make<VkCommandPoolCreateInfo>(VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO);
        commands.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        commands.queueFamilyIndex = queue_family_;
        CHECK_VK(vkCreateCommandPool(device_, &commands, nullptr, &command_pool_));
        auto buffer =
                Make<VkCommandBufferAllocateInfo>(VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO);
        buffer.commandPool = command_pool_;
        buffer.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        buffer.commandBufferCount = 1;
        CHECK_VK(vkAllocateCommandBuffers(device_, &buffer, &commands_));
        auto fence = Make<VkFenceCreateInfo>(VK_STRUCTURE_TYPE_FENCE_CREATE_INFO);
        CHECK_VK(vkCreateFence(device_, &fence, nullptr, &fence_));
        return true;
    }

    // Called by several threads.
    bool CreatePass(int pass) {
        struct Shader {
            const uint32_t* code;
            size_t size;
            int32_t mode;
        };
        static constexpr Shader shaders[kPassCount] = {
                {kPrepareShader, sizeof(kPrepareShader), 0},
                {kUnpackShader, sizeof(kUnpackShader), 0},
                {kMotionShader, sizeof(kMotionShader), 2},
                {kLevelShader, sizeof(kLevelShader), 2},
                {kMotionShader, sizeof(kMotionShader), 0},
                {kMotionShader, sizeof(kMotionShader), 3},
                {kLevelShader, sizeof(kLevelShader), 0},
                {kTemporalShader, sizeof(kTemporalShader), 0},
                {kTemporalShader, sizeof(kTemporalShader), 1},
                {kSpatialShader, sizeof(kSpatialShader), 0},
                {kSpatialShader, sizeof(kSpatialShader), 1},
                {kDevelopShader, sizeof(kDevelopShader), 0},
                {kDevelopShader, sizeof(kDevelopShader), 1},
                {kDevelopShader, sizeof(kDevelopShader), 2},
                {kDirectShader, sizeof(kDirectShader), 0},
                {kDirectShader, sizeof(kDirectShader), 1},
                {kDirectShader, sizeof(kDirectShader), 2},
                {kScaleShader, sizeof(kScaleShader), 0},
                {kScaleShader, sizeof(kScaleShader), 1},
                {kScaleShader, sizeof(kScaleShader), 2},
                {kUnpackShader, sizeof(kUnpackShader), 1},
                {kUnpackShader, sizeof(kUnpackShader), 2},
                {kMotionShader, sizeof(kMotionShader), 1},
                {kLevelShader, sizeof(kLevelShader), 1},
                {kMergeShader, sizeof(kMergeShader), 0},
                {kMergeShader, sizeof(kMergeShader), 1},
                {kMergeShader, sizeof(kMergeShader), 3},
                {kMergeShader, sizeof(kMergeShader), 2},
                {kLookShader, sizeof(kLookShader), 0},
                {kSpatialShader, sizeof(kSpatialShader), 2}};
        const Shader& shader = shaders[pass];
        const int32_t mode = shader.mode;
        const VkSpecializationMapEntry entry = {0, 0, sizeof(mode)};
        const VkSpecializationInfo variant = {1, &entry, sizeof(mode), &mode};
        auto code = Make<VkShaderModuleCreateInfo>(VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO);
        code.pCode = shader.code;
        code.codeSize = shader.size;
        VkShaderModule module;
        CHECK_VK(vkCreateShaderModule(device_, &code, nullptr, &module));
        auto pipeline =
                Make<VkComputePipelineCreateInfo>(VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO);
        pipeline.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
        pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
        pipeline.stage.module = module;
        pipeline.stage.pName = "main";
        // Ignored by the shaders without variants.
        pipeline.stage.pSpecializationInfo = &variant;
        pipeline.layout = pipeline_layout_;
        const VkResult result = vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &pipeline,
                                                         nullptr, &passes_[pass]);
        vkDestroyShaderModule(device_, module, nullptr);
        CHECK_VK(result);
        return true;
    }

    bool CreateParams() {
        auto info = Make<VkBufferCreateInfo>(VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO);
        info.size = sizeof(Params);
        info.usage = VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT;
        CHECK_VK(vkCreateBuffer(device_, &info, nullptr, &params_buffer_));
        VkMemoryRequirements needs;
        vkGetBufferMemoryRequirements(device_, params_buffer_, &needs);
        const int type =
                MemoryType(needs.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                                         VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        if (type < 0) return false;
        auto memory = Make<VkMemoryAllocateInfo>(VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO);
        memory.allocationSize = needs.size;
        memory.memoryTypeIndex = static_cast<uint32_t>(type);
        CHECK_VK(vkAllocateMemory(device_, &memory, nullptr, &params_memory_));
        CHECK_VK(vkBindBufferMemory(device_, params_buffer_, params_memory_, 0));
        void* data = nullptr;
        CHECK_VK(vkMapMemory(device_, params_memory_, 0, VK_WHOLE_SIZE, 0, &data));
        params_ = static_cast<Params*>(data);
        *params_ = {};
        return true;
    }

    // A memory type out of `types` with the properties `wanted`, or -1.
    int MemoryType(uint32_t types, VkMemoryPropertyFlags wanted) const {
        for (uint32_t i = 0; i < memory_.memoryTypeCount; ++i) {
            if ((types & (1u << i)) && (memory_.memoryTypes[i].propertyFlags & wanted) == wanted) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    void DestroyImage(Image* image) {
        vkDestroyImageView(device_, image->view, nullptr);
        vkDestroyImage(device_, image->image, nullptr);
        vkFreeMemory(device_, image->memory, nullptr);
        *image = {};
    }

    bool EnsureImage(Image* image, VkFormat format, Size size) {
        if (image->view != VK_NULL_HANDLE && image->size.Contains(size)) return true;
        // Zooming changes the size a lot; do not allocate for every step.
        size.width = std::max(size.width, image->size.width);
        size.height = std::max(size.height, image->size.height);
        DestroyImage(image);
        auto info = Make<VkImageCreateInfo>(VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO);
        info.imageType = VK_IMAGE_TYPE_2D;
        info.format = format;
        info.extent = {static_cast<uint32_t>(size.width), static_cast<uint32_t>(size.height), 1};
        info.mipLevels = 1;
        info.arrayLayers = 1;
        info.samples = VK_SAMPLE_COUNT_1_BIT;
        info.tiling = VK_IMAGE_TILING_OPTIMAL;
        info.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        CHECK_VK(vkCreateImage(device_, &info, nullptr, &image->image));
        VkMemoryRequirements needs;
        vkGetImageMemoryRequirements(device_, image->image, &needs);
        const int type = MemoryType(needs.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (type < 0) return false;
        auto memory = Make<VkMemoryAllocateInfo>(VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO);
        memory.allocationSize = needs.size;
        memory.memoryTypeIndex = static_cast<uint32_t>(type);
        CHECK_VK(vkAllocateMemory(device_, &memory, nullptr, &image->memory));
        CHECK_VK(vkBindImageMemory(device_, image->image, image->memory, 0));
        auto view = Make<VkImageViewCreateInfo>(VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO);
        view.image = image->image;
        view.viewType = VK_IMAGE_VIEW_TYPE_2D;
        view.format = format;
        view.subresourceRange = kWholeImage;
        CHECK_VK(vkCreateImageView(device_, &view, nullptr, &image->view));
        image->size = size;
        return true;
    }

    bool AllocateSet(VkDescriptorSetLayout layout, VkDescriptorSet* set) {
        auto info =
                Make<VkDescriptorSetAllocateInfo>(VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO);
        info.descriptorPool = descriptor_pool_;
        info.descriptorSetCount = 1;
        info.pSetLayouts = &layout;
        CHECK_VK(vkAllocateDescriptorSets(device_, &info, set));
        return true;
    }

    void DestroyOutput(Output* output) {
        vkDestroyBuffer(device_, output->buffer, nullptr);
        vkFreeMemory(device_, output->memory, nullptr);  // also unmaps it
        const VkDescriptorSet set = output->set;
        *output = {};
        output->set = set;
    }

    // One that no image refers to, or null.
    Output* FreeOutput(size_t size) {
        const auto output =
                std::find_if(outputs_.begin(), outputs_.end(),
                             [](const Output& output) { return output.lease.use_count() <= 1; });
        if (output == outputs_.end()) {
            LOG(ERROR) << "all outputs are in use";
            return nullptr;
        }
        return EnsureOutput(&*output, size) ? &*output : nullptr;
    }

    static VkMappedMemoryRange WholeRange(const Output& output) {
        auto range = Make<VkMappedMemoryRange>(VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE);
        range.memory = output.memory;
        range.size = VK_WHOLE_SIZE;
        return range;
    }

    // For the CPU to see what the GPU wrote.
    bool Invalidate(const Output& output) {
        if (output.coherent) return true;
        const VkMappedMemoryRange range = WholeRange(output);
        CHECK_VK(vkInvalidateMappedMemoryRanges(device_, 1, &range));
        return true;
    }

    bool EnsureOutput(Output* output, size_t size) {
        if (output->data != nullptr && output->size >= size) return true;
        DestroyOutput(output);
        auto info = Make<VkBufferCreateInfo>(VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO);
        info.size = size;
        info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
        CHECK_VK(vkCreateBuffer(device_, &info, nullptr, &output->buffer));
        VkMemoryRequirements needs;
        vkGetBufferMemoryRequirements(device_, output->buffer, &needs);
        // The CPU reads all of it, which needs caches.
        constexpr VkMemoryPropertyFlags kCached =
                VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_CACHED_BIT;
        int type = MemoryType(needs.memoryTypeBits, kCached | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        output->coherent = type >= 0;
        if (type < 0) type = MemoryType(needs.memoryTypeBits, kCached);
        if (type < 0) {
            LOG(ERROR) << "no cached memory";
            return false;
        }
        auto memory = Make<VkMemoryAllocateInfo>(VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO);
        memory.allocationSize = needs.size;
        memory.memoryTypeIndex = static_cast<uint32_t>(type);
        CHECK_VK(vkAllocateMemory(device_, &memory, nullptr, &output->memory));
        CHECK_VK(vkBindBufferMemory(device_, output->buffer, output->memory, 0));
        void* data = nullptr;
        CHECK_VK(vkMapMemory(device_, output->memory, 0, VK_WHOLE_SIZE, 0, &data));
        output->data = static_cast<uint8_t*>(data);
        output->size = size;

        if (output->set == VK_NULL_HANDLE && !AllocateSet(set_layouts_[1], &output->set))
            return false;
        const VkDescriptorBufferInfo buffer = {output->buffer, 0, VK_WHOLE_SIZE};
        auto write = Make<VkWriteDescriptorSet>(VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET);
        write.dstSet = output->set;
        write.descriptorCount = 1;
        write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        write.pBufferInfo = &buffer;
        vkUpdateDescriptorSets(device_, 1, &write, 0, nullptr);
        return true;
    }

    void ReleaseInputs() {
        for (auto& [fd, input] : inputs_) DestroyInput(&input);
        inputs_.clear();
    }

    void DestroyInput(Input* input) {
        if (input->set != VK_NULL_HANDLE) {
            vkFreeDescriptorSets(device_, descriptor_pool_, 1, &input->set);
        }
        vkDestroyBuffer(device_, input->buffer, nullptr);
        vkFreeMemory(device_, input->memory, nullptr);
        *input = {};
    }

    // The descriptor set for a capture buffer, imported when first seen.
    VkDescriptorSet InputSet(const Job& job) {
        if (const auto known = inputs_.find(job.dmabuf); known != inputs_.end()) {
            return known->second.set;
        }
        if (inputs_.size() >= kMaxInputs) ReleaseInputs();
        Input input;
        if (!Import(job, &input)) {
            DestroyInput(&input);
            return VK_NULL_HANDLE;
        }
        inputs_[job.dmabuf] = input;
        return input.set;
    }

    bool Import(const Job& job, Input* input) {
        constexpr auto kDmabuf = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
        auto external = Make<VkExternalMemoryBufferCreateInfo>(
                VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO);
        external.handleTypes = kDmabuf;
        auto info = Make<VkBufferCreateInfo>(VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO);
        info.pNext = &external;
        info.size = job.dmabuf_size;
        info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
        CHECK_VK(vkCreateBuffer(device_, &info, nullptr, &input->buffer));
        VkMemoryRequirements needs;
        vkGetBufferMemoryRequirements(device_, input->buffer, &needs);
        auto properties = Make<VkMemoryFdPropertiesKHR>(VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR);
        CHECK_VK(vkGetMemoryFdPropertiesKHR(device_, kDmabuf, job.dmabuf, &properties));
        const int type = MemoryType(needs.memoryTypeBits & properties.memoryTypeBits, 0);
        if (type < 0) {
            LOG(ERROR) << "can not import capture buffers";
            return false;
        }
        auto import = Make<VkImportMemoryFdInfoKHR>(VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR);
        import.handleType = kDmabuf;
        import.fd = fcntl(job.dmabuf, F_DUPFD_CLOEXEC, 0);  // Vulkan takes it over
        if (import.fd < 0) return false;
        auto memory = Make<VkMemoryAllocateInfo>(VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO);
        memory.pNext = &import;
        memory.allocationSize = std::max<VkDeviceSize>(needs.size, job.dmabuf_size);
        memory.memoryTypeIndex = static_cast<uint32_t>(type);
        if (const VkResult result = vkAllocateMemory(device_, &memory, nullptr, &input->memory);
            result != VK_SUCCESS) {
            close(import.fd);
            CHECK_VK(result);
        }
        CHECK_VK(vkBindBufferMemory(device_, input->buffer, input->memory, 0));

        if (!AllocateSet(set_layouts_[0], &input->set)) return false;
        const VkDescriptorBufferInfo raw = {input->buffer, 0, VK_WHOLE_SIZE};
        auto write = Make<VkWriteDescriptorSet>(VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET);
        write.dstSet = input->set;
        write.descriptorCount = 1;
        write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        write.pBufferInfo = &raw;
        vkUpdateDescriptorSets(device_, 1, &write, 0, nullptr);
        return true;
    }

    void Bind(uint32_t index, VkDescriptorSet set) {
        vkCmdBindDescriptorSets(commands_, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_layout_, index,
                                1, &set, 0, nullptr);
    }
    void BindImages(VkDescriptorSet set) { Bind(2, set); }

    // A pass over all blocks in use.
    void DispatchWork(Pass pass) {
        const auto& work = params_->work;
        Dispatch(pass, Groups(work[2] - work[0], 8), Groups(work[3] - work[1], 8));
    }

    // Fills `motion_`, then changes some of it with the pass `level`.
    void FindMotion(Pass pass, Pass level) {
        const auto& work = params_->work;
        // One more, as the region need not start with a tile.
        Dispatch(pass, Groups(work[2] - work[0], kSmall * kTile) + 1,
                 Groups(work[3] - work[1], kSmall * kTile) + 1);
        BarrierToMotion();
        Dispatch(level, 1, 1);
    }

    // To a pass that changes some of what it reads of it.
    void BarrierToMotion() {
        Barrier(motion_, VK_ACCESS_SHADER_WRITE_BIT,
                VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT, VK_IMAGE_LAYOUT_GENERAL);
    }

    void BarrierToHost() {
        auto to_host = Make<VkMemoryBarrier>(VK_STRUCTURE_TYPE_MEMORY_BARRIER);
        to_host.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
        to_host.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
        vkCmdPipelineBarrier(commands_, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                             VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &to_host, 0, nullptr, 0, nullptr);
    }

    void Dispatch(Pass pass, uint32_t x, uint32_t y) {
        vkCmdBindPipeline(commands_, VK_PIPELINE_BIND_POINT_COMPUTE, passes_[pass]);
        vkCmdDispatch(commands_, x, y, 1);
    }

    // The previous content of an image is not needed.
    void StartWriting(const Image& image) {
        Barrier(image, 0, VK_ACCESS_SHADER_WRITE_BIT, VK_IMAGE_LAYOUT_UNDEFINED);
    }
    void StopWriting(const Image& image) {
        Barrier(image, VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT,
                VK_IMAGE_LAYOUT_GENERAL);
    }
    // Reads and changes what the last pass wrote.
    void ContinueWriting(const Image& image) {
        Barrier(image, VK_ACCESS_SHADER_WRITE_BIT,
                VK_ACCESS_SHADER_READ_BIT | VK_ACCESS_SHADER_WRITE_BIT, VK_IMAGE_LAYOUT_GENERAL);
    }
    void Barrier(const Image& image, VkAccessFlags from, VkAccessFlags to, VkImageLayout layout) {
        auto barrier = Make<VkImageMemoryBarrier>(VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER);
        barrier.srcAccessMask = from;
        barrier.dstAccessMask = to;
        barrier.oldLayout = layout;
        barrier.newLayout = VK_IMAGE_LAYOUT_GENERAL;
        barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
        barrier.image = image.image;
        barrier.subresourceRange = kWholeImage;
        vkCmdPipelineBarrier(commands_, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                             VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1,
                             &barrier);
    }

    static constexpr std::array<const char*, 2> kExtensions = {
            VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
            VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME};
    static constexpr VkImageSubresourceRange kWholeImage = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};

    static constexpr VkDescriptorType kWritten = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    static constexpr VkDescriptorType kRead = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    static constexpr VkDescriptorType kImageTypes[kBindingCount] = {
            VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER,
            kWritten,
            kRead,  // mosaic
            kWritten,
            kRead,  // denoised
            kRead,  // history
            kWritten,
            kRead,  // count, old count
            kWritten,
            kRead,  // small image of the new frame
            kWritten,
            kRead,  // small denoised image
            kRead,  // small history
            kWritten,
            kRead,  // motion
            kWritten,
            kRead,  // lens
            kRead,  // count
            kWritten,
            kRead,  // developed
            kWritten,
            kWritten,  // merged, worth; read as well
            kWritten,
            kRead,  // look
    };
    // One for every other frame, that for HDR, and `exchange_`.
    static constexpr uint32_t kExtraSets = 5;

#define DECLARE(name) PFN_vk##name vk##name = nullptr;
    VK_INSTANCE_FUNCTIONS(DECLARE)
    VK_DEVICE_FUNCTIONS(DECLARE)
#undef DECLARE

    // Whether there is a device and all functions.
    bool loaded_ = false;
    VkInstance instance_ = VK_NULL_HANDLE;
    VkPhysicalDevice physical_device_ = VK_NULL_HANDLE;
    VkPhysicalDeviceMemoryProperties memory_ = {};
    uint32_t queue_family_ = 0;
    VkDevice device_ = VK_NULL_HANDLE;
    VkQueue queue_ = VK_NULL_HANDLE;
    VkSampler sampler_ = VK_NULL_HANDLE;
    std::array<VkDescriptorSetLayout, 3> set_layouts_ = {};
    VkDescriptorPool descriptor_pool_ = VK_NULL_HANDLE;
    VkPipelineLayout pipeline_layout_ = VK_NULL_HANDLE;
    std::array<VkPipeline, kPassCount> passes_ = {};
    VkCommandPool command_pool_ = VK_NULL_HANDLE;
    VkCommandBuffer commands_ = VK_NULL_HANDLE;
    VkFence fence_ = VK_NULL_HANDLE;

    // All but the last are of the whole frame, of which only a part may be in
    // use, see Params::work.
    Image mosaic_;
    std::array<Image, 2> denoised_;
    std::array<Image, 2> count_;
    Image small_new_;
    std::array<Image, 2> small_;
    Image motion_;
    Image lens_;
    Image developed_;
    // For HDR, there once needed. They hold the merged image of `reference_`.
    Image merged_;
    Image worth_;
    Image small_merged_;
    // The reference, when that is not what was denoised last.
    Image base_;
    Image look_;
    std::array<VkDescriptorSet, 2> image_sets_ = {};
    VkDescriptorSet hdr_set_ = VK_NULL_HANDLE;
    VkDescriptorSet base_set_ = VK_NULL_HANDLE;  // to unpack `base_`
    // The last job, without its buffer being of use any more.
    Job reference_;
    Rendering reference_rendering_;
    bool can_start_hdr_ = false;
    bool hdr_single_ = false;
    Exposure hdr_reference_ = {};
    VkBuffer params_buffer_ = VK_NULL_HANDLE;
    VkDeviceMemory params_memory_ = VK_NULL_HANDLE;
    Params* params_ = nullptr;
    int effort_ = kMaxEffort;
    int late_frames_ = 0;
    // What `effort_` is for, and whether it is for this frame.
    double budget_ms_ = 0.0;
    Size limited_size_;
    bool limited_ = false;
    std::chrono::steady_clock::time_point submit_time_;
    // Which of the pairs of images the next frame writes.
    int turn_ = 0;
    // The other ones hold the previous frame, which had these gains.
    bool has_history_ = false;
    std::array<double, 3> history_gains_ = {1.0, 1.0, 1.0};
    double history_sensitivity_ = 0.0;
    std::array<int32_t, 4> old_work_ = {};
    std::array<Output, kOutputs> outputs_;
    // What the CPU has to work out for HDR.
    Output exchange_;
    // By file descriptor.
    std::map<int, Input> inputs_;
    bool submitted_ = false;
    Result result_ = {};
};

}  // namespace

std::unique_ptr<GpuIsp> GpuIsp::Create() {
    auto isp = std::make_unique<VulkanIsp>();
    if (!isp->Init()) return nullptr;
    return isp;
}

bool GpuIsp::Supports(const BayerFormat& bayer) {
    return bayer.packing == BayerPacking::kMipi10;
}

}  // namespace aidl::android::hardware::camera::mainline
