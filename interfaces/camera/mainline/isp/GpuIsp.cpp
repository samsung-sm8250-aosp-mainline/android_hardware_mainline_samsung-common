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
#include <cstring>
#include <map>
#include <string>
#include <vector>

#include <android-base/logging.h>
#include <android-base/properties.h>

#include "isp/shaders/Shaders.h"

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

// The passes; the last three are variants of one shader, see scale.comp.
enum Pass { kUnpack, kDevelop, kScaleCopy, kScaleReduce, kScaleEnlarge, kPassCount };

// Must match shaders/common.glsl.
struct Push {
    int32_t frame[2];
    int32_t origin[2];
    int32_t size[2];
    int32_t out_size[2];
    int32_t raw_stride;
    int32_t raw_offset;
    int32_t red[2];
    int32_t half_size;
    int32_t y_stride;
    int32_t uv_stride;
    int32_t u_offset;
    int32_t v_offset;
    float black;
    float gain[3];
    float detail;
    float saturation;
    float ccm[9];
};
static_assert(sizeof(Push) == 128, "the size every Vulkan device supports");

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
    F(CmdPushConstants)             \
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
            DestroyImage(&mosaic_);
            DestroyImage(&developed_);
            for (auto& output : outputs_) DestroyOutput(&output);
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
        const Size developed = job.half ? Size{job.region.width / 2, job.region.height / 2}
                                        : Size{job.region.width, job.region.height};
        const int32_t y_stride = AlignUp(job.output.width, 64);
        const int32_t uv_stride = y_stride / 2;
        const int32_t rows = AlignUp(job.output.height, 2);
        const size_t y_size = static_cast<size_t>(y_stride) * rows;
        const size_t uv_size = static_cast<size_t>(uv_stride) * (rows / 2);
        if (!EnsureImage(&mosaic_, kMosaicFormat, {job.frame.width / 2, job.frame.height / 2}) ||
            !EnsureImage(&developed_, kDevelopedFormat, developed)) {
            return false;
        }
        const auto output =
                std::find_if(outputs_.begin(), outputs_.end(),
                             [](const Output& output) { return output.lease.use_count() <= 1; });
        if (output == outputs_.end()) {
            LOG(ERROR) << "all outputs are in use";
            return false;
        }
        if (!EnsureOutput(&*output, y_size + 2 * uv_size + I420Image::kSlack)) return false;
        const VkDescriptorSet sets[] = {InputSet(job), output->set};
        if (sets[0] == VK_NULL_HANDLE) return false;

        Push push = {};
        push.frame[0] = job.frame.width;
        push.frame[1] = job.frame.height;
        push.origin[0] = job.region.x;
        push.origin[1] = job.region.y;
        push.size[0] = developed.width;
        push.size[1] = developed.height;
        push.out_size[0] = job.output.width;
        push.out_size[1] = job.output.height;
        push.raw_stride = static_cast<int32_t>(job.stride);
        push.raw_offset = static_cast<int32_t>(job.offset);
        for (int i = 0; i < 4; ++i) {
            if (job.bayer.pattern[i] == BayerColor::kRed) {
                push.red[0] = i % 2;
                push.red[1] = i / 2;
            }
        }
        push.half_size = job.half;
        push.y_stride = y_stride;
        push.uv_stride = uv_stride;
        push.u_offset = static_cast<int32_t>(y_size);
        push.v_offset = static_cast<int32_t>(y_size + uv_size);
        push.black = static_cast<float>(job.black);
        for (int i = 0; i < 3; ++i) {
            push.gain[i] = static_cast<float>(job.gains[i] / (job.white - job.black));
        }
        push.detail = static_cast<float>(job.detail);
        push.saturation = static_cast<float>(job.saturation);
        for (int i = 0; i < 9; ++i) {
            push.ccm[i] = job.ccm != nullptr ? static_cast<float>((*job.ccm)[i])
                                             : (i % 4 == 0 ? 1.0f : 0.0f);
        }

        // A single read per pixel is enough for sizes this close, such as 4032
        // to 3840, and takes half the time.
        const bool reduce = job.output.width * 8 < developed.width * 7;
        const Pass scale = job.output == developed ? kScaleCopy
                           : reduce                ? kScaleReduce
                                                   : kScaleEnlarge;
        auto begin = Make<VkCommandBufferBeginInfo>(VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO);
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        CHECK_VK(vkBeginCommandBuffer(commands_, &begin));
        vkCmdBindDescriptorSets(commands_, VK_PIPELINE_BIND_POINT_COMPUTE, pipeline_layout_, 0, 2,
                                sets, 0, nullptr);
        vkCmdPushConstants(commands_, pipeline_layout_, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                           sizeof(push), &push);
        // The region with up to 8 pixels around it, see unpack.comp.
        StartWriting(mosaic_);
        Dispatch(kUnpack, Groups(job.region.width + 12, 64), Groups(job.region.height + 12, 16));
        StopWriting(mosaic_);
        StartWriting(developed_);
        Dispatch(kDevelop, Groups(developed.width, job.half ? 8 : 32),
                 Groups(developed.height, job.half ? 8 : 16));
        StopWriting(developed_);
        Dispatch(scale, Groups(job.output.width, 64), Groups(job.output.height, 16));
        auto to_host = Make<VkMemoryBarrier>(VK_STRUCTURE_TYPE_MEMORY_BARRIER);
        to_host.srcAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
        to_host.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
        vkCmdPipelineBarrier(commands_, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                             VK_PIPELINE_STAGE_HOST_BIT, 0, 1, &to_host, 0, nullptr, 0, nullptr);
        CHECK_VK(vkEndCommandBuffer(commands_));

        auto submit = Make<VkSubmitInfo>(VK_STRUCTURE_TYPE_SUBMIT_INFO);
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &commands_;
        CHECK_VK(vkQueueSubmit(queue_, 1, &submit, fence_));
        submitted_ = true;
        uint8_t* const y = output->data;
        result_ = {&*output, y, y + y_size, y + y_size + uv_size, y_stride, uv_stride, job.output};
        return true;
    }

    bool Finish(I420Image* out) override {
        if (!submitted_) return false;
        CHECK_VK(vkWaitForFences(device_, 1, &fence_, VK_TRUE, kTimeoutNs));
        submitted_ = false;
        CHECK_VK(vkResetFences(device_, 1, &fence_));
        if (!result_.output->coherent) {
            auto range = Make<VkMappedMemoryRange>(VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE);
            range.memory = result_.output->memory;
            range.size = VK_WHOLE_SIZE;
            CHECK_VK(vkInvalidateMappedMemoryRanges(device_, 1, &range));
        }
        out->Borrow(result_.y, result_.u, result_.v, result_.y_stride, result_.uv_stride,
                    result_.size, result_.output->lease);
        return true;
    }

    void ReleaseBuffers() override {
        if (submitted_) {
            vkDeviceWaitIdle(device_);
            vkResetFences(device_, 1, &fence_);
            submitted_ = false;
        }
        ReleaseInputs();
    }

  private:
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
        for (const VkFormat format : {kMosaicFormat, kDevelopedFormat}) {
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

        // All passes share the sets: the raw frame and both images as written
        // and as read; the output.
        constexpr VkDescriptorType kInputTypes[] = {
                VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
                VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE,
                VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER};
        std::vector<VkDescriptorSetLayoutBinding> bindings;
        for (const VkDescriptorType type : kInputTypes) {
            bindings.push_back({static_cast<uint32_t>(bindings.size()), type, 1,
                                VK_SHADER_STAGE_COMPUTE_BIT, nullptr});
        }
        auto layout_info = Make<VkDescriptorSetLayoutCreateInfo>(
                VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO);
        layout_info.bindingCount = bindings.size();
        layout_info.pBindings = bindings.data();
        CHECK_VK(vkCreateDescriptorSetLayout(device_, &layout_info, nullptr, &set_layouts_[0]));
        layout_info.bindingCount = 1;  // a storage buffer, too
        CHECK_VK(vkCreateDescriptorSetLayout(device_, &layout_info, nullptr, &set_layouts_[1]));
        const VkDescriptorPoolSize sizes[] = {
                {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, kMaxInputs + kOutputs},
                {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 2 * kMaxInputs},
                {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 2 * kMaxInputs}};
        auto pool = Make<VkDescriptorPoolCreateInfo>(VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO);
        pool.flags = VK_DESCRIPTOR_POOL_CREATE_FREE_DESCRIPTOR_SET_BIT;
        pool.maxSets = kMaxInputs + kOutputs;
        pool.poolSizeCount = std::size(sizes);
        pool.pPoolSizes = sizes;
        CHECK_VK(vkCreateDescriptorPool(device_, &pool, nullptr, &descriptor_pool_));

        const VkPushConstantRange range = {VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(Push)};
        auto layout =
                Make<VkPipelineLayoutCreateInfo>(VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO);
        layout.setLayoutCount = set_layouts_.size();
        layout.pSetLayouts = set_layouts_.data();
        layout.pushConstantRangeCount = 1;
        layout.pPushConstantRanges = &range;
        CHECK_VK(vkCreatePipelineLayout(device_, &layout, nullptr, &pipeline_layout_));

        const std::pair<const uint32_t*, size_t> shaders[] = {
                {kUnpackShader, sizeof(kUnpackShader)},
                {kDevelopShader, sizeof(kDevelopShader)},
                {kScaleShader, sizeof(kScaleShader)}};
        for (size_t i = 0; i < passes_.size(); ++i) {
            const auto& shader = shaders[std::min<size_t>(i, kScaleCopy)];
            const int32_t mode = static_cast<int32_t>(i) - kScaleCopy;
            const VkSpecializationMapEntry entry = {0, 0, sizeof(mode)};
            const VkSpecializationInfo variant = {1, &entry, sizeof(mode), &mode};
            auto code = Make<VkShaderModuleCreateInfo>(VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO);
            code.pCode = shader.first;
            code.codeSize = shader.second;
            VkShaderModule module;
            CHECK_VK(vkCreateShaderModule(device_, &code, nullptr, &module));
            auto pipeline = Make<VkComputePipelineCreateInfo>(
                    VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO);
            pipeline.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            pipeline.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
            pipeline.stage.module = module;
            pipeline.stage.pName = "main";
            if (i >= kScaleCopy) pipeline.stage.pSpecializationInfo = &variant;
            pipeline.layout = pipeline_layout_;
            const VkResult result = vkCreateComputePipelines(device_, VK_NULL_HANDLE, 1, &pipeline,
                                                             nullptr, &passes_[i]);
            vkDestroyShaderModule(device_, module, nullptr);
            CHECK_VK(result);
        }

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
        ReleaseInputs();  // their descriptor sets refer to the image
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
        const VkDescriptorImageInfo images[] = {
                {sampler_, mosaic_.view, VK_IMAGE_LAYOUT_GENERAL},
                {sampler_, developed_.view, VK_IMAGE_LAYOUT_GENERAL}};
        std::vector<VkWriteDescriptorSet> writes;
        const auto write = [&](uint32_t binding, VkDescriptorType type,
                               const VkDescriptorBufferInfo* buffer,
                               const VkDescriptorImageInfo* image) {
            auto entry = Make<VkWriteDescriptorSet>(VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET);
            entry.dstSet = input->set;
            entry.dstBinding = binding;
            entry.descriptorCount = 1;
            entry.descriptorType = type;
            entry.pBufferInfo = buffer;
            entry.pImageInfo = image;
            writes.push_back(entry);
        };
        write(0, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, &raw, nullptr);
        write(1, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, nullptr, &images[0]);
        write(2, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, nullptr, &images[0]);
        write(3, VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, nullptr, &images[1]);
        write(4, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, nullptr, &images[1]);
        vkUpdateDescriptorSets(device_, writes.size(), writes.data(), 0, nullptr);
        return true;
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
    std::array<VkDescriptorSetLayout, 2> set_layouts_ = {};
    VkDescriptorPool descriptor_pool_ = VK_NULL_HANDLE;
    VkPipelineLayout pipeline_layout_ = VK_NULL_HANDLE;
    std::array<VkPipeline, kPassCount> passes_ = {};
    VkCommandPool command_pool_ = VK_NULL_HANDLE;
    VkCommandBuffer commands_ = VK_NULL_HANDLE;
    VkFence fence_ = VK_NULL_HANDLE;

    Image mosaic_;
    Image developed_;
    std::array<Output, kOutputs> outputs_;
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
