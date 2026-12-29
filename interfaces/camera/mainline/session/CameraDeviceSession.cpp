/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineCamera_Session"

#include "session/CameraDeviceSession.h"

#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <cerrno>
#include <chrono>

#include <aidl/android/hardware/graphics/common/BufferUsage.h>
#include <android-base/logging.h>
#include <android-base/properties.h>
#include <android/sync.h>
#include <system/camera_metadata.h>

#include "convert/FormatConverter.h"
#include "device/RequestTemplates.h"
#include "jpeg/JpegOutput.h"
#include "session/RequestSettings.h"
#include "utils/Status.h"

namespace aidl::android::hardware::camera::mainline {

namespace {

using ::aidl::android::hardware::camera::common::Status;
using ::aidl::android::hardware::common::NativeHandle;
using ::aidl::android::hardware::common::fmq::MQDescriptor;
using ::aidl::android::hardware::common::fmq::SynchronizedReadWrite;
using ::aidl::android::hardware::graphics::common::BufferUsage;
using ::aidl::android::hardware::graphics::common::PixelFormat;
using device::BufferStatus;
using device::CaptureRequest;
using device::CaptureResult;
using device::ErrorCode;
using device::ErrorMsg;
using device::NotifyMsg;
using device::ShutterMsg;
using device::StreamBuffer;

// Size of the request and result metadata queues.
constexpr size_t kMetadataQueueSize = 1 << 20;

// Largest streams to use kMaxStreamBuffers for.
constexpr int64_t kMaxExtraBuffersArea = 3840LL * 2160;

// Longest time to wait for the consumer to release an output buffer.
constexpr int kAcquireFenceTimeoutMs = 1000;
// How long the end of the last request may take after its result.
constexpr std::chrono::milliseconds kIdleTimeout{500};

bool IsEmpty(const NativeHandle& handle) {
    return handle.fds.empty() && handle.ints.empty();
}

// The pixel format buffers of a stream are allocated with.
PixelFormat EffectiveFormat(const device::Stream& stream, bool prefer_rgb) {
    if (stream.format != PixelFormat::IMPLEMENTATION_DEFINED) return stream.format;
    // Video encoders want YUV; everything else may get RGB when preferred,
    // which GPU based consumers handle best.
    const bool encoder = (static_cast<int64_t>(stream.usage) &
                          static_cast<int64_t>(BufferUsage::VIDEO_ENCODER)) != 0;
    return prefer_rgb && !encoder ? PixelFormat::RGBA_8888 : PixelFormat::YCBCR_420_888;
}

// The resolution, relative to the frame, above which an output of `size` that
// shows `view` of the frame does not get any sharper.
double SufficientScale(PixelFormat format, Size size, const Rect& view) {
    if (format == PixelFormat::BLOB) return 1.0;
    // Has its own copy of the frame.
    if (format == PixelFormat::RAW16) return 0.0;
    const Rect crop = CenterCropToAspect(view, size);
    // Do not enlarge more than a capture mode may need, see StreamPlanner.
    return std::min(std::max(static_cast<double>(size.width) / std::max(crop.width, 1),
                             static_cast<double>(size.height) / std::max(crop.height, 1)),
                    StreamPlanner::kMaxEnlargement);
}

}  // namespace

std::shared_ptr<CameraDeviceSession> CameraDeviceSession::Create(
        std::string name, std::shared_ptr<const CameraDescription> description,
        std::shared_ptr<device::ICameraDeviceCallback> callback, const DeviceOpeners& open,
        std::shared_ptr<GraphicBuffers> buffers, Status* status, std::shared_ptr<Flash> flash) {
    auto failed = [&](const ::android::base::ResultError<>& error) {
        LOG(ERROR) << name << ": " << error.message();
        const int code = error.code().value();
        *status = code == ENODEV || code == ENOENT ? Status::CAMERA_DISCONNECTED
                  : code == EBUSY                  ? Status::CAMERA_IN_USE
                                                   : Status::INTERNAL_ERROR;
        return nullptr;
    };

    auto device = open.video(description->candidate().info.path);
    if (!device.ok()) return failed(device.error());
    std::unique_ptr<PipelineController> pipeline;
    if (description->candidate().pipeline != nullptr) {
        auto controller = PipelineController::Open(description->candidate().pipeline, open);
        if (!controller.ok()) return failed(controller.error());
        pipeline = std::move(*controller);
    }

    auto session = ::ndk::SharedRefBase::make<CameraDeviceSession>(
            std::move(name), std::move(description), std::move(callback), std::move(*device),
            std::move(pipeline), std::move(buffers), std::move(flash));
    if (session->request_queue_ == nullptr || session->result_queue_ == nullptr) {
        *status = Status::INTERNAL_ERROR;
        return nullptr;
    }
    session->worker_ = std::thread([raw = session.get()] { raw->Run(); });
    session->delivery_thread_ = std::thread([raw = session.get()] { raw->RunDeliveries(); });
    LOG(INFO) << session->name_ << ": session opened";
    *status = Status::OK;
    return session;
}

namespace {

std::unique_ptr<const Tuning> LoadTuning(const Properties::DeviceProperties& properties) {
    return properties.tuning.has_value() ? Tuning::Load(*properties.tuning) : nullptr;
}

}  // namespace

CameraDeviceSession::CameraDeviceSession(std::string name,
                                         std::shared_ptr<const CameraDescription> description,
                                         std::shared_ptr<device::ICameraDeviceCallback> callback,
                                         std::unique_ptr<VideoDevice> device,
                                         std::unique_ptr<PipelineController> pipeline,
                                         std::shared_ptr<GraphicBuffers> buffers,
                                         std::shared_ptr<Flash> flash)
    : name_(std::move(name)),
      description_(std::move(description)),
      callback_(std::move(callback)),
      buffers_(std::move(buffers)),
      flash_(std::move(flash)),
      capture_(std::move(device), std::move(pipeline),
               description_->candidate().properties.black_level,
               description_->candidate().properties.ae_target,
               description_->candidate().properties.ccm,
               LoadTuning(description_->candidate().properties)),
      flash_control_(flash_ != nullptr) {
    if (description_->candidate().gpu_isp) capture_.UseGpu(description_->candidate().gpu_devfreq);
    jpeg_context_.characteristics = &description_->characteristics();
    jpeg_context_.make = ::android::base::GetProperty("ro.product.manufacturer", "");
    // External cameras are their own product.
    jpeg_context_.model = description_->internal()
                                  ? ::android::base::GetProperty("ro.product.model", "")
                                  : description_->candidate().info.card;
    request_queue_ = std::make_unique<MetadataQueue>(kMetadataQueueSize, false);
    if (!request_queue_->isValid()) {
        LOG(ERROR) << name_ << ": invalid request metadata queue";
        request_queue_.reset();
    }
    result_queue_ = std::make_unique<MetadataQueue>(kMetadataQueueSize, false);
    if (!result_queue_->isValid()) {
        LOG(ERROR) << name_ << ": invalid result metadata queue";
        result_queue_.reset();
    }
}

CameraDeviceSession::~CameraDeviceSession() {
    close();
}

bool CameraDeviceSession::IsClosed() {
    std::lock_guard<std::mutex> lock(lock_);
    return closed_;
}

::ndk::ScopedAStatus CameraDeviceSession::close() {
    {
        std::lock_guard<std::mutex> lock(lock_);
        if (closed_) return ::ndk::ScopedAStatus::ok();
        // Pending requests are returned with errors on the way out.
        stopping_ = true;
    }
    changed_.notify_all();
    if (worker_.joinable()) worker_.join();
    {
        std::lock_guard<std::mutex> lock(lock_);
        no_more_deliveries_ = true;
    }
    changed_.notify_all();
    if (delivery_thread_.joinable()) delivery_thread_.join();

    std::lock_guard<std::mutex> lock(lock_);
    capture_.Stop();
    if (flash_ != nullptr) flash_->Release();
    FreeAllBuffersLocked();
    streams_.clear();
    closed_ = true;
    LOG(INFO) << name_ << ": session closed";
    return ::ndk::ScopedAStatus::ok();
}

::ndk::ScopedAStatus CameraDeviceSession::configureStreams(
        const device::StreamConfiguration& config, std::vector<device::HalStream>* hal_streams) {
    hal_streams->clear();
    std::string why;
    const auto mode = description_->PlanStreams(config, &why);
    if (!mode.has_value()) {
        LOG(ERROR) << name_ << ": configureStreams: " << why;
        return ToBinderStatus(Status::ILLEGAL_ARGUMENT);
    }

    std::unique_lock<std::mutex> lock(lock_);
    if (closed_ || stopping_) return ToBinderStatus(Status::INTERNAL_ERROR);
    // Results are sent a moment before a request is over.
    if (!changed_.wait_for(lock, kIdleTimeout, [&] { return IsIdle(); })) {
        LOG(ERROR) << name_ << ": configureStreams with requests in flight";
        return ToBinderStatus(Status::INTERNAL_ERROR);
    }

    const bool prefer_rgb = description_->candidate().prefer_rgb;
    std::map<int32_t, OutputStream> streams;
    for (const auto& stream : config.streams) {
        const PixelFormat format = EffectiveFormat(stream, prefer_rgb);
        // The framework sizes JPEG buffers itself and says so in bufferSize.
        const int32_t buffer_size = format != PixelFormat::BLOB ? 0
                                    : stream.bufferSize > 0     ? stream.bufferSize
                                                                : description_->jpeg_max_size();
        streams[stream.id] = {{stream.width, stream.height}, format, buffer_size};

        device::HalStream hal;
        hal.id = stream.id;
        hal.overrideFormat = format;
        hal.producerUsage = BufferUsage::CPU_WRITE_OFTEN;
        hal.consumerUsage = static_cast<BufferUsage>(0);
        // An encoder may not have the address space for more of the large ones.
        hal.maxBuffers = streams[stream.id].size.Area() > kMaxExtraBuffersArea ? kPipelineMaxDepth
                                                                               : kMaxStreamBuffers;
        hal.overrideDataSpace = stream.dataSpace;
        hal.supportOffline = false;
        hal.enableHalBufferManager = false;
        hal_streams->push_back(std::move(hal));
        LOG(INFO) << name_ << ": stream " << stream.id << ": " << stream.width << "x"
                  << stream.height << " " << toString(stream.format) << " -> " << toString(format);
    }

    // Buffers of streams that are gone.
    for (auto it = buffer_cache_.begin(); it != buffer_cache_.end();) {
        if (streams.count(it->first) != 0) {
            ++it;
            continue;
        }
        for (auto& [id, handle] : it->second) buffers_->Free(handle);
        it = buffer_cache_.erase(it);
    }
    streams_ = std::move(streams);
    planned_sizes_.clear();
    for (const auto& [id, stream] : streams_) {
        if (stream.format == PixelFormat::RAW16) {
            // Needs the mode it got.
            planned_sizes_.clear();
            break;
        }
        planned_sizes_.push_back(stream.size);
    }
    planned_fps_ = StreamPlanner::kDefaultFrameRate;
    capture_.Configure(*mode);
    return ::ndk::ScopedAStatus::ok();
}

::ndk::ScopedAStatus CameraDeviceSession::configureStreamsV2(
        const device::StreamConfiguration& config, device::ConfigureStreamsRet* result) {
    return configureStreams(config, &result->halStreams);
}

::ndk::ScopedAStatus CameraDeviceSession::constructDefaultRequestSettings(
        device::RequestTemplate type, device::CameraMetadata* settings) {
    auto metadata = BuildRequestTemplate(*description_, type);
    if (!metadata.has_value()) {
        *settings = {};
        return ToBinderStatus(Status::ILLEGAL_ARGUMENT);
    }
    *settings = metadata->ToAidl();
    return ::ndk::ScopedAStatus::ok();
}

::ndk::ScopedAStatus CameraDeviceSession::flush() {
    std::unique_lock<std::mutex> lock(lock_);
    if (closed_) return ::ndk::ScopedAStatus::ok();
    flushing_ = true;
    changed_.notify_all();
    changed_.wait(lock, [&] { return IsIdle(); });
    flushing_ = false;
    return ::ndk::ScopedAStatus::ok();
}

::ndk::ScopedAStatus CameraDeviceSession::getCaptureRequestMetadataQueue(
        MQDescriptor<int8_t, SynchronizedReadWrite>* queue) {
    *queue = request_queue_->dupeDesc();
    return ::ndk::ScopedAStatus::ok();
}

::ndk::ScopedAStatus CameraDeviceSession::getCaptureResultMetadataQueue(
        MQDescriptor<int8_t, SynchronizedReadWrite>* queue) {
    *queue = result_queue_->dupeDesc();
    return ::ndk::ScopedAStatus::ok();
}

::ndk::ScopedAStatus CameraDeviceSession::isReconfigurationRequired(
        const device::CameraMetadata& /*old_params*/, const device::CameraMetadata& /*new_params*/,
        bool* required) {
    // There are no session parameters.
    *required = false;
    return ::ndk::ScopedAStatus::ok();
}

::ndk::ScopedAStatus CameraDeviceSession::processCaptureRequest(
        const std::vector<CaptureRequest>& requests, const std::vector<device::BufferCache>& caches,
        int32_t* processed) {
    *processed = 0;
    {
        std::lock_guard<std::mutex> lock(lock_);
        if (closed_ || stopping_) return ToBinderStatus(Status::INTERNAL_ERROR);
        FreeBuffersLocked(caches);
    }

    for (const auto& request : requests) {
        PendingRequest pending;
        const Status status = Prepare(request, &pending);
        if (status != Status::OK) {
            LOG(ERROR) << name_ << ": rejected request " << request.frameNumber;
            return ToBinderStatus(status);
        }
        {
            std::lock_guard<std::mutex> lock(lock_);
            queue_.push_back(std::move(pending));
        }
        changed_.notify_all();
        ++*processed;
    }
    return ::ndk::ScopedAStatus::ok();
}

Status CameraDeviceSession::Prepare(const CaptureRequest& request, PendingRequest* pending) {
    pending->frame_number = request.frameNumber;
    if (request.inputBuffer.streamId != -1) {
        LOG(ERROR) << name_ << ": reprocessing is not supported";
        return Status::ILLEGAL_ARGUMENT;
    }
    if (request.outputBuffers.empty()) {
        LOG(ERROR) << name_ << ": request " << request.frameNumber << " without output buffers";
        return Status::ILLEGAL_ARGUMENT;
    }

    // Settings come through the queue or inline; the queue has to be read in
    // request order.
    device::CameraMetadata from_queue;
    const device::CameraMetadata* raw = &request.settings;
    if (request.fmqSettingsSize > 0) {
        from_queue.metadata.resize(static_cast<size_t>(request.fmqSettingsSize));
        if (request_queue_ == nullptr ||
            !request_queue_->read(reinterpret_cast<int8_t*>(from_queue.metadata.data()),
                                  from_queue.metadata.size())) {
            LOG(ERROR) << name_ << ": failed to read settings of request " << request.frameNumber;
            return Status::INTERNAL_ERROR;
        }
        raw = &from_queue;
    }

    std::lock_guard<std::mutex> lock(lock_);
    if (!raw->metadata.empty()) {
        auto settings = Metadata::FromAidl(*raw);
        if (!settings.has_value()) return Status::ILLEGAL_ARGUMENT;
        pending->settings = std::make_shared<const Metadata>(std::move(*settings));
    } else if (last_settings_ != nullptr) {
        pending->settings = last_settings_;
    } else {
        LOG(ERROR) << name_ << ": first request " << request.frameNumber << " without settings";
        return Status::ILLEGAL_ARGUMENT;
    }

    for (const StreamBuffer& buffer : request.outputBuffers) {
        auto stream = streams_.find(buffer.streamId);
        if (stream == streams_.end()) {
            LOG(ERROR) << name_ << ": request " << request.frameNumber << ": unknown stream "
                       << buffer.streamId;
            return Status::ILLEGAL_ARGUMENT;
        }

        auto& cache = buffer_cache_[buffer.streamId];
        auto cached = cache.find(buffer.bufferId);
        if (cached == cache.end()) {
            if (IsEmpty(buffer.buffer)) {
                LOG(ERROR) << name_ << ": unknown buffer " << buffer.bufferId << " of stream "
                           << buffer.streamId;
                return Status::ILLEGAL_ARGUMENT;
            }
            buffer_handle_t handle = buffers_->Import(buffer.buffer);
            if (handle == nullptr) return Status::INTERNAL_ERROR;
            cached = cache.emplace(buffer.bufferId, handle).first;
        }

        OutputBuffer output;
        output.stream_id = buffer.streamId;
        output.buffer_id = buffer.bufferId;
        output.stream = stream->second;
        output.handle = cached->second;
        if (!buffer.acquireFence.fds.empty() && buffer.acquireFence.fds[0].get() >= 0) {
            output.acquire_fence.reset(dup(buffer.acquireFence.fds[0].get()));
        }
        pending->outputs.push_back(std::move(output));
    }
    // Those of a rejected request do not count.
    last_settings_ = pending->settings;
    return Status::OK;
}

void CameraDeviceSession::FreeBuffersLocked(const std::vector<device::BufferCache>& caches) {
    for (const auto& entry : caches) {
        auto stream = buffer_cache_.find(entry.streamId);
        if (stream == buffer_cache_.end()) continue;
        auto buffer = stream->second.find(entry.bufferId);
        if (buffer == stream->second.end()) continue;
        buffers_->Free(buffer->second);
        stream->second.erase(buffer);
    }
}

void CameraDeviceSession::FreeAllBuffersLocked() {
    for (auto& [stream, cache] : buffer_cache_) {
        for (auto& [id, handle] : cache) buffers_->Free(handle);
    }
    buffer_cache_.clear();
}

::ndk::ScopedAStatus CameraDeviceSession::signalStreamFlush(
        const std::vector<int32_t>& /*stream_ids*/, int32_t /*stream_config_counter*/) {
    return ::ndk::ScopedAStatus::ok();
}

::ndk::ScopedAStatus CameraDeviceSession::switchToOffline(
        const std::vector<int32_t>& /*streams*/, device::CameraOfflineSessionInfo* /*info*/,
        std::shared_ptr<device::ICameraOfflineSession>* session) {
    *session = nullptr;
    return ToBinderStatus(Status::OPERATION_NOT_SUPPORTED);
}

::ndk::ScopedAStatus CameraDeviceSession::repeatingRequestEnd(
        int32_t /*frame_number*/, const std::vector<int32_t>& /*stream_ids*/) {
    return ::ndk::ScopedAStatus::ok();
}

void CameraDeviceSession::Run() {
    while (true) {
        PendingRequest request;
        bool discard;
        uint8_t depth;
        {
            std::unique_lock<std::mutex> lock(lock_);
            changed_.wait(lock, [&] { return stopping_ || !queue_.empty(); });
            if (queue_.empty()) break;
            request = std::move(queue_.front());
            queue_.pop_front();
            busy_ = true;
            discard = flushing_ || stopping_;
            // Requests queued behind this one, plus this one.
            depth = static_cast<uint8_t>(std::min<size_t>(queue_.size() + 1, kPipelineMaxDepth));
        }

        if (discard) {
            FinishDelivery();
            Fail(request, ErrorCode::ERROR_REQUEST);
        } else {
            Process(request, depth);
        }

        {
            std::lock_guard<std::mutex> lock(lock_);
            busy_ = false;
        }
        changed_.notify_all();
    }
}

void CameraDeviceSession::Process(PendingRequest& request, uint8_t pipeline_depth) {
    if (device_lost_) {
        FinishDelivery();
        Fail(request, ErrorCode::ERROR_REQUEST);
        return;
    }

    RequestSettings parsed = ParseSettings(*request.settings, *description_);
    if (parsed.fps_range[1] != planned_fps_) {
        // Another capture mode may be the better one now.
        planned_fps_ = parsed.fps_range[1];
        const auto mode = description_->Replan(planned_sizes_, planned_fps_);
        if (mode.has_value() && mode->size != capture_.mode().size) capture_.Configure(*mode);
    }
    for (auto* spot : {&parsed.af_region, &parsed.ae_region}) {
        *spot = ToCaptureFraction(*spot, description_->active_array(), capture_.size());
    }
    FlashControl::Plan flash;
    bool hdr = false;
    I420Image& frame = frames_[frame_];
    ::android::base::Result<int64_t> captured = [&]() -> ::android::base::Result<int64_t> {
        if (auto prepared = capture_.Prepare(parsed); !prepared.ok()) {
            LightFlash(false);
            flash_control_.Unlit();
            return prepared.error();
        }
        const auto now = []() -> int64_t {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::steady_clock::now().time_since_epoch()).count();
        };
        flash = flash_control_.Begin(parsed, now());
        if (flash.lit && !flash.keep_lit && flash_ != nullptr && flash_->HasStrobe()) {
            constexpr int32_t kStrobeTimeoutUs = 400'000;
            LightFlash(false);
            if (flash_->Strobe(kStrobeTimeoutUs)) {
                flash_lit_ = true;
            } else {
                LightFlash(true);
            }
            // A queued pre-flash frame predates the change in intensity.
            flash.not_before_ns = now() + FlashControl::kSettleNs;
        } else {
            LightFlash(flash.lit);
        }
        const bool want_raw = std::any_of(request.outputs.begin(), request.outputs.end(),
                                          [](const OutputBuffer& output) {
                                              return output.stream.format == PixelFormat::RAW16;
                                          });
        const Rect view =
                ToCaptureCoordinates(parsed.region, description_->active_array(), capture_.size());
        double scale = 0.0;
        for (const auto& output : request.outputs) {
            scale = std::max(scale, SufficientScale(output.stream.format, output.stream.size, view));
        }
        capture_.SetView(view, scale);
        // The flash is for one frame, and raw ones can not be merged.
        hdr = parsed.hdr && (!flash.lit || flash.keep_lit) && !want_raw && !parsed.black;
        if (hdr) capture_.StartHdr();
        return capture_.Capture(&frame, flash.not_before_ns, want_raw ? &raw_frame_ : nullptr);
    }();
    if (!captured.ok() || (flash.lit && !flash.keep_lit)) {
        // Fired for this frame only.
        LightFlash(false);
        flash_control_.Unlit();
    }
    const int64_t timestamp = captured.ok() ? *captured : 0;
    if (captured.ok()) {
        if (flash_control_.WantsBrightness(parsed)) {
            flash_control_.SetBrightness(MeanLuma(frame), capture_.short_of_light());
        }

        NotifyMsg shutter;
        shutter.set<NotifyMsg::Tag::shutter>(ShutterMsg{.frameNumber = request.frame_number,
                                                        .timestamp = timestamp,
                                                        .readoutTimestamp = timestamp});
        Notify({shutter});

        if (hdr) {
            // Without the other frames there still is the first one.
            const auto merged = capture_.FinishHdr(&frame);
            if (!merged.ok()) {
                LOG(ERROR) << name_ << ": HDR: " << merged.error().message();
                if (merged.error().code().value() == ENODEV) captured = merged.error();
            }
        }
    }
    if (!captured.ok()) {
        FinishDelivery();
        LOG(ERROR) << name_ << ": request " << request.frame_number << ": "
                   << captured.error().message();
        if (captured.error().code().value() == ENODEV) {
            // The device is gone for good.
            device_lost_ = true;
            NotifyMsg message;
            message.set<NotifyMsg::Tag::error>(ErrorMsg{
                    .frameNumber = 0, .errorStreamId = -1, .errorCode = ErrorCode::ERROR_DEVICE});
            Notify({message});
        }
        Fail(request, ErrorCode::ERROR_REQUEST);
        return;
    }
    // Camera privacy: every output of the request is black.
    if (parsed.black) {
        FillBlack(&frame);
        std::fill(raw_frame_.samples.begin(), raw_frame_.samples.end(), 0);
    }

    const Rect region = capture_.ToImage(
            ToCaptureCoordinates(parsed.region, description_->active_array(), capture_.size()));
    Metadata metadata = BuildResult(*request.settings, parsed, timestamp, pipeline_depth);
    const bool searching =
            flash.ae_state == ANDROID_CONTROL_AE_STATE_CONVERGED && !capture_.ae_converged();
    metadata.SetU8(ANDROID_CONTROL_AE_STATE,
                   searching ? ANDROID_CONTROL_AE_STATE_SEARCHING : flash.ae_state);
    metadata.SetU8(ANDROID_CONTROL_AF_STATE, capture_.af_state());
    metadata.SetU8(ANDROID_FLASH_STATE, flash.flash_state);
    metadata.SetU8(ANDROID_LENS_STATE, capture_.lens_state());
    const SensorSettings sensor = capture_.sensor_settings();
    metadata.SetI32(ANDROID_SENSOR_SENSITIVITY, sensor.sensitivity);
    metadata.SetI64(ANDROID_SENSOR_EXPOSURE_TIME, sensor.exposure_time_ns);
    metadata.SetI64(ANDROID_SENSOR_FRAME_DURATION, sensor.frame_duration_ns);
    metadata.Set(ANDROID_COLOR_CORRECTION_GAINS,
                 std::vector<float>(std::begin(sensor.color_gains), std::end(sensor.color_gains)));
    if (description_->has_raw()) {
        const auto neutral = [](float gain) -> camera_metadata_rational_t {
            if (!std::isfinite(gain) || gain <= 0.0f) return {1, 1};
            return {10000, static_cast<int32_t>(std::lround(std::clamp(gain, 0.01f, 100.f) * 10000))};
        };
        metadata.Set(ANDROID_SENSOR_NEUTRAL_COLOR_POINT,
                     std::vector<camera_metadata_rational_t>{
                             neutral(sensor.color_gains[0]), {1, 1}, neutral(sensor.color_gains[3])});
        metadata.SetFloat(ANDROID_LENS_APERTURE, description_->aperture());
        metadata.SetFloat(ANDROID_LENS_FOCAL_LENGTH, description_->focal_length());
    }

    const bool still = std::any_of(request.outputs.begin(), request.outputs.end(),
                                   [](const OutputBuffer& output) {
                                       return output.stream.format == PixelFormat::BLOB ||
                                              output.stream.format == PixelFormat::RAW16;
                                   });
    Delivery delivery = {std::move(request), &frame, region, std::move(metadata)};
    FinishDelivery();
    if (still) {
        Deliver(delivery);
        return;
    }
    {
        std::lock_guard<std::mutex> lock(lock_);
        delivery_ = std::move(delivery);
    }
    changed_.notify_all();
    frame_ = (frame_ + 1) % frames_.size();
}

void CameraDeviceSession::FinishDelivery() {
    std::unique_lock<std::mutex> lock(lock_);
    changed_.wait(lock, [&] { return !delivery_.has_value(); });
}

void CameraDeviceSession::RunDeliveries() {
    while (true) {
        {
            std::unique_lock<std::mutex> lock(lock_);
            changed_.wait(lock, [&] { return delivery_.has_value() || no_more_deliveries_; });
            if (!delivery_.has_value()) break;
        }
        // Nobody else touches it until it is reset.
        Deliver(*delivery_);
        {
            std::lock_guard<std::mutex> lock(lock_);
            delivery_.reset();
        }
        changed_.notify_all();
    }
}

void CameraDeviceSession::Deliver(Delivery& delivery) {
    PendingRequest& request = delivery.request;
    CaptureResult result;
    result.frameNumber = request.frame_number;
    result.inputBuffer.streamId = -1;
    result.partialResult = 1;
    std::vector<NotifyMsg> errors;
    for (auto& output : request.outputs) {
        const bool ok = WriteOutput(output, *delivery.image, delivery.region, *request.settings);
        if (!ok) {
            NotifyMsg error;
            error.set<NotifyMsg::Tag::error>(ErrorMsg{.frameNumber = request.frame_number,
                                                      .errorStreamId = output.stream_id,
                                                      .errorCode = ErrorCode::ERROR_BUFFER});
            errors.push_back(std::move(error));
        }
        result.outputBuffers.push_back(ReturnBuffer(output, ok));
    }
    if (!errors.empty()) Notify(errors);
    SendResult(std::move(result), &delivery.metadata);
}

void CameraDeviceSession::LightFlash(bool lit) {
    if (flash_ == nullptr || lit == flash_lit_) return;
    flash_->SetLit(lit);
    flash_lit_ = lit;
}

bool CameraDeviceSession::WriteOutput(OutputBuffer& output, const I420Image& image,
                                      const Rect& region, const Metadata& settings) {
    if (output.acquire_fence.get() >= 0) {
        if (sync_wait(output.acquire_fence.get(), kAcquireFenceTimeoutMs) != 0) {
            PLOG(ERROR) << name_ << ": buffer " << output.buffer_id << " of stream "
                        << output.stream_id << " not released in time";
            return false;
        }
        output.acquire_fence.reset();
    }

    const Size size = output.stream.size;
    bool ok = false;
    switch (output.stream.format) {
        case PixelFormat::YCBCR_420_888:
            if (auto destination = buffers_->LockYuv(output.handle, size)) {
                ok = ScaleToYuv(image, CenterCropToAspect(region, size), size, *destination,
                                &scratch_, &delivery_pool_);
                buffers_->Unlock(output.handle);
            }
            break;
        case PixelFormat::RGBA_8888:
            if (auto destination = buffers_->Lock(output.handle, size)) {
                ok = ScaleToRgba(image, CenterCropToAspect(region, size), size, *destination,
                                 &scratch_, &delivery_pool_);
                buffers_->Unlock(output.handle);
            }
            break;
        case PixelFormat::BLOB: {
            // BLOB buffers are one row of buffer_size bytes.
            const Size bytes = {output.stream.buffer_size, 1};
            if (auto destination = buffers_->Lock(output.handle, bytes)) {
                ok = WriteJpeg(image, region, size, settings, jpeg_context_, destination->data,
                               static_cast<size_t>(output.stream.buffer_size), &jpeg_workspace_);
                buffers_->Unlock(output.handle);
            }
            break;
        }
        case PixelFormat::RAW16:
            if (raw_frame_.size == size && !raw_frame_.samples.empty()) {
                if (auto destination = buffers_->Lock(output.handle, size, true)) {
                    const int32_t stride = destination->stride_bytes;
                    for (int32_t row = 0; row < size.height; ++row) {
                        memcpy(destination->data + static_cast<size_t>(row) * stride,
                               raw_frame_.samples.data() + static_cast<size_t>(row) * size.width,
                               static_cast<size_t>(size.width) * 2);
                    }
                    ok = true;
                    buffers_->Unlock(output.handle);
                }
            }
            break;
        default:
            LOG(ERROR) << name_ << ": stream " << output.stream_id << ": unsupported format "
                       << toString(output.stream.format);
            break;
    }
    return ok;
}

StreamBuffer CameraDeviceSession::ReturnBuffer(OutputBuffer& output, bool ok) {
    StreamBuffer buffer;
    buffer.streamId = output.stream_id;
    buffer.bufferId = output.buffer_id;
    buffer.status = ok ? BufferStatus::OK : BufferStatus::ERROR;
    // A buffer that was never waited for still belongs to its previous
    // user: hand the acquire fence back as release fence.
    if (output.acquire_fence.get() >= 0) {
        buffer.releaseFence.fds.emplace_back(output.acquire_fence.release());
    }
    return buffer;
}

void CameraDeviceSession::Fail(PendingRequest& request, ErrorCode code) {
    NotifyMsg message;
    message.set<NotifyMsg::Tag::error>(
            ErrorMsg{.frameNumber = request.frame_number, .errorStreamId = -1, .errorCode = code});
    Notify({message});

    CaptureResult result;
    result.frameNumber = request.frame_number;
    result.inputBuffer.streamId = -1;
    result.partialResult = 0;
    for (auto& output : request.outputs) {
        result.outputBuffers.push_back(ReturnBuffer(output, false));
    }
    SendResult(std::move(result), nullptr);
}

void CameraDeviceSession::SendResult(CaptureResult result, const Metadata* metadata) {
    std::lock_guard<std::mutex> lock(result_lock_);
    if (metadata != nullptr) {
        device::CameraMetadata aidl = metadata->ToAidl();
        const size_t size = aidl.metadata.size();
        if (result_queue_ != nullptr && size <= result_queue_->availableToWrite() &&
            result_queue_->write(reinterpret_cast<const int8_t*>(aidl.metadata.data()), size)) {
            result.fmqResultSize = static_cast<int64_t>(size);
        } else {
            result.fmqResultSize = 0;
            result.result = std::move(aidl);
        }
    }
    std::vector<CaptureResult> results;
    results.push_back(std::move(result));
    const auto status = callback_->processCaptureResult(results);
    if (!status.isOk()) {
        LOG(ERROR) << name_ << ": processCaptureResult: " << status.getDescription();
    }
}

void CameraDeviceSession::Notify(const std::vector<NotifyMsg>& messages) {
    const auto status = callback_->notify(messages);
    if (!status.isOk()) LOG(ERROR) << name_ << ": notify: " << status.getDescription();
}

}  // namespace aidl::android::hardware::camera::mainline
