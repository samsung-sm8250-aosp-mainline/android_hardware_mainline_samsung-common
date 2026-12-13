/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#define LOG_TAG "MainlineVibrator"

#include "vibrator-impl/Vibrator.h"

#include <android-base/logging.h>
#include <android-base/parsedouble.h>
#include <android-base/properties.h>
#include <dirent.h>
#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace aidl {
namespace android {
namespace hardware {
namespace vibrator {

static constexpr int32_t kComposeDelayMaxMs = 1000;
static constexpr int32_t kComposeSizeMax = 256;

static constexpr int32_t kErrorInvalidDuration = 1;

static constexpr const char* kPropertyDevice = "vendor.vibrator.device";
static constexpr const char* kPropertyResonantFrequency = "vendor.vibrator.resonant_frequency_hz";
static constexpr const char* kPropertyQFactor = "vendor.vibrator.q_factor";

static bool getFloatProperty(const std::string& key, float* out) {
    std::string value = ::android::base::GetProperty(key, "");
    if (value.empty()) {
        return false;
    }
    return ::android::base::ParseFloat(value, out);
}

Vibrator::Vibrator() = default;

Vibrator::~Vibrator() {
    std::lock_guard lock(mMutex);
    ++mGeneration;
    mIsVibrating = false;
    mVibrationCallback = nullptr;
    mGlobalVibrationCallback = nullptr;
    stopEffectLocked();
    mCv.notify_all();
}

bool Vibrator::init() {
    if (!findDevice()) {
        LOG(WARNING) << "no FF-capable input device found, running in no-op mode";
    } else {
        LOG(INFO) << "using device " << mDevicePath << " (" << mDeviceName << ")";

        if (!queryCapabilities()) {
            LOG(ERROR) << "failed to query FF capabilities";
        }
    }

    loadProperties();
    return true;
}

void Vibrator::loadProperties() {
    getFloatProperty(kPropertyResonantFrequency, &mCachedResonantFrequency);
    getFloatProperty(kPropertyQFactor, &mCachedQFactor);

    mCachedClickDuration = ::android::base::GetIntProperty<int32_t>(
            "vendor.vibrator.effect.click.duration_ms", 30);
    mCachedDoubleClickDuration = ::android::base::GetIntProperty<int32_t>(
            "vendor.vibrator.effect.double_click.duration_ms", 80);
    mCachedTickDuration =
            ::android::base::GetIntProperty<int32_t>("vendor.vibrator.effect.tick.duration_ms", 15);
    mCachedThudDuration =
            ::android::base::GetIntProperty<int32_t>("vendor.vibrator.effect.thud.duration_ms", 50);
    mCachedPopDuration =
            ::android::base::GetIntProperty<int32_t>("vendor.vibrator.effect.pop.duration_ms", 10);
    mCachedHeavyClickDuration = ::android::base::GetIntProperty<int32_t>(
            "vendor.vibrator.effect.heavy_click.duration_ms", 50);
    mCachedTextureTickDuration = ::android::base::GetIntProperty<int32_t>(
            "vendor.vibrator.effect.texture_tick.duration_ms", 10);
    mCachedRingtoneDuration = ::android::base::GetIntProperty<int32_t>(
            "vendor.vibrator.effect.ringtone.duration_ms", 500);

    LOG(INFO) << "cached properties - resonant_freq=" << mCachedResonantFrequency
              << " q_factor=" << mCachedQFactor << " click=" << mCachedClickDuration << "ms"
              << " double_click=" << mCachedDoubleClickDuration << "ms"
              << " tick=" << mCachedTickDuration << "ms"
              << " thud=" << mCachedThudDuration << "ms"
              << " pop=" << mCachedPopDuration << "ms"
              << " heavy_click=" << mCachedHeavyClickDuration << "ms"
              << " texture_tick=" << mCachedTextureTickDuration << "ms"
              << " ringtone=" << mCachedRingtoneDuration << "ms";
}

bool Vibrator::findDevice() {
    std::string propDevice = ::android::base::GetProperty(kPropertyDevice, "");
    if (!propDevice.empty()) {
        LOG(INFO) << "using device path from property: " << propDevice;
        mEventFd.reset(open(propDevice.c_str(), O_RDWR | O_CLOEXEC));
        if (!mEventFd.ok()) {
            PLOG(ERROR) << "failed to open " << propDevice;
            return false;
        }
        mDevicePath = propDevice;

        char name[256] = {};
        if (ioctl(mEventFd.get(), EVIOCGNAME(sizeof(name) - 1), name) >= 0) {
            mDeviceName = name;
        }
        return true;
    }

    const std::filesystem::path inputDir("/dev/input");
    std::error_code ec;
    std::vector<std::filesystem::path> candidates;

    for (const auto& entry : std::filesystem::directory_iterator(inputDir, ec)) {
        if (entry.is_character_file(ec) &&
            entry.path().filename().string().find("event") != std::string::npos) {
            candidates.push_back(entry.path());
        }
    }

    if (ec) {
        LOG(ERROR) << "error scanning /dev/input: " << ec.message();
        return false;
    }

    std::sort(candidates.begin(), candidates.end());

    for (const auto& path : candidates) {
        ::android::base::unique_fd fd(open(path.c_str(), O_RDWR | O_CLOEXEC));
        if (!fd.ok()) {
            continue;
        }

        uint8_t evBits[(EV_MAX + 7) / 8] = {};
        if (ioctl(fd.get(), EVIOCGBIT(0, sizeof(evBits)), evBits) < 0) {
            continue;
        }

        if (!(evBits[EV_FF / 8] & (1 << (EV_FF % 8)))) {
            continue;
        }

        uint8_t ffBits[(FF_MAX + 7) / 8] = {};
        if (ioctl(fd.get(), EVIOCGBIT(EV_FF, sizeof(ffBits)), ffBits) < 0) {
            continue;
        }

        bool hasAnyEffect = false;
        for (int i = 0; i <= FF_MAX; i++) {
            if (ffBits[i / 8] & (1 << (i % 8))) {
                hasAnyEffect = true;
                break;
            }
        }

        if (!hasAnyEffect) {
            continue;
        }

        mEventFd = std::move(fd);
        mDevicePath = path.string();

        char name[256] = {};
        if (ioctl(mEventFd.get(), EVIOCGNAME(sizeof(name) - 1), name) >= 0) {
            mDeviceName = name;
        }

        memcpy(mFfBits, ffBits, std::min(sizeof(mFfBits), sizeof(ffBits)));
        LOG(INFO) << "found FF device " << mDevicePath << " (" << mDeviceName << ")";
        return true;
    }

    return false;
}

bool Vibrator::queryCapabilities() {
    uint8_t ffBits[(FF_MAX + 7) / 8] = {};
    if (ioctl(mEventFd.get(), EVIOCGBIT(EV_FF, sizeof(ffBits)), ffBits) < 0) {
        PLOG(ERROR) << "failed to query FF effects";
        return false;
    }
    memcpy(mFfBits, ffBits, std::min(sizeof(mFfBits), sizeof(ffBits)));

    LOG(INFO) << "FF_RUMBLE " << (hasFfEffect(FF_RUMBLE) ? "supported" : "not supported");
    LOG(INFO) << "FF_CONSTANT " << (hasFfEffect(FF_CONSTANT) ? "supported" : "not supported");
    LOG(INFO) << "FF_PERIODIC " << (hasFfEffect(FF_PERIODIC) ? "supported" : "not supported");

    return true;
}

bool Vibrator::hasFfEffect(int type) const {
    if (type < 0 || type > FF_MAX) {
        return false;
    }
    return mFfBits[type / 8] & (1 << (type % 8));
}

uint16_t Vibrator::amplitudeToMagnitude(float amplitude) const {
    if (amplitude <= 0.0f) {
        return 0;
    }
    if (amplitude > 1.0f) {
        amplitude = 1.0f;
    }
    return static_cast<uint16_t>(amplitude * UINT16_MAX);
}

float Vibrator::getAmplitudeForStrength(EffectStrength strength) const {
    switch (strength) {
        case EffectStrength::LIGHT:
            return 0.33f;
        case EffectStrength::MEDIUM:
            return 0.67f;
        case EffectStrength::STRONG:
            return 1.0f;
        default:
            return 0.5f;
    }
}

int32_t Vibrator::getEffectDurationMs(Effect effect) const {
    switch (effect) {
        case Effect::CLICK:
            return mCachedClickDuration;
        case Effect::DOUBLE_CLICK:
            return mCachedDoubleClickDuration;
        case Effect::TICK:
            return mCachedTickDuration;
        case Effect::THUD:
            return mCachedThudDuration;
        case Effect::POP:
            return mCachedPopDuration;
        case Effect::HEAVY_CLICK:
            return mCachedHeavyClickDuration;
        case Effect::TEXTURE_TICK:
            return mCachedTextureTickDuration;
        case Effect::RINGTONE_1:
        case Effect::RINGTONE_2:
        case Effect::RINGTONE_3:
        case Effect::RINGTONE_4:
        case Effect::RINGTONE_5:
        case Effect::RINGTONE_6:
        case Effect::RINGTONE_7:
        case Effect::RINGTONE_8:
        case Effect::RINGTONE_9:
        case Effect::RINGTONE_10:
        case Effect::RINGTONE_11:
        case Effect::RINGTONE_12:
        case Effect::RINGTONE_13:
        case Effect::RINGTONE_14:
        case Effect::RINGTONE_15:
            return mCachedRingtoneDuration;
        default:
            return 0;
    }
}

int32_t Vibrator::getPrimitiveDurationMs(CompositePrimitive primitive) const {
    switch (primitive) {
        case CompositePrimitive::NOOP:
            return 0;
        case CompositePrimitive::CLICK:
            return 30;
        case CompositePrimitive::THUD:
            return 50;
        case CompositePrimitive::SPIN:
            return 80;
        case CompositePrimitive::QUICK_RISE:
            return 60;
        case CompositePrimitive::SLOW_RISE:
            return 100;
        case CompositePrimitive::QUICK_FALL:
            return 60;
        case CompositePrimitive::LIGHT_TICK:
            return 15;
        case CompositePrimitive::LOW_TICK:
            return 20;
        default:
            return 0;
    }
}

bool Vibrator::uploadEffectLocked(int32_t durationMs, float amplitude) {
    if (!mEventFd.ok()) {
        return false;
    }

    stopEffectLocked();

    if (durationMs <= 0) {
        return false;
    }

    uint16_t magnitude = amplitudeToMagnitude(amplitude);
    if (magnitude == 0) {
        return false;
    }

    struct ff_effect effect = {};
    effect.type = FF_RUMBLE;
    effect.id = -1;
    effect.u.rumble.strong_magnitude = magnitude;
    effect.u.rumble.weak_magnitude = magnitude;
    effect.replay.length = static_cast<uint16_t>(
            std::clamp(durationMs, 1, static_cast<int32_t>(UINT16_MAX)));
    effect.replay.delay = 0;

    if (ioctl(mEventFd.get(), EVIOCSFF, &effect) < 0) {
        PLOG(ERROR) << "failed to upload FF effect";
        return false;
    }

    mLastEffectId = effect.id;
    LOG(VERBOSE) << "uploaded effect id=" << effect.id << " duration=" << durationMs
                 << "ms amplitude=" << amplitude << " magnitude=" << magnitude;
    return true;
}

bool Vibrator::playEffectLocked(int effectId) {
    if (!mEventFd.ok() || effectId < 0) {
        return false;
    }

    struct input_event play = {};
    play.type = EV_FF;
    play.code = static_cast<uint16_t>(effectId);
    play.value = 1;

    if (write(mEventFd.get(), &play, sizeof(play)) == -1) {
        PLOG(ERROR) << "failed to play effect " << effectId;
        return false;
    }

    LOG(VERBOSE) << "playing effect " << effectId;
    return true;
}

bool Vibrator::stopEffectLocked() {
    if (!mEventFd.ok()) {
        return false;
    }

    if (mLastEffectId >= 0) {
        struct input_event stop = {};
        stop.type = EV_FF;
        stop.code = static_cast<uint16_t>(mLastEffectId);
        stop.value = 0;

        if (write(mEventFd.get(), &stop, sizeof(stop)) == -1) {
            PLOG(ERROR) << "failed to stop effect " << mLastEffectId;
        }

        eraseEffectLocked(mLastEffectId);
        mLastEffectId = -1;
    }

    return true;
}

bool Vibrator::eraseEffectLocked(int effectId) {
    if (!mEventFd.ok()) {
        return false;
    }

    if (ioctl(mEventFd.get(), EVIOCRMFF, effectId) < 0) {
        PLOG(ERROR) << "failed to erase effect " << effectId;
        return false;
    }

    LOG(VERBOSE) << "erased effect " << effectId;
    return true;
}

uint64_t Vibrator::beginVibrationLocked(
        const std::shared_ptr<IVibratorCallback>& callback,
        std::shared_ptr<IVibratorCallback>* prevCallback,
        std::shared_ptr<IVibratorCallback>* prevGlobalCallback) {
    uint64_t generation = ++mGeneration;
    stopEffectLocked();
    *prevCallback = std::move(mVibrationCallback);
    *prevGlobalCallback = std::move(mGlobalVibrationCallback);
    mVibrationCallback = callback;
    mGlobalVibrationCallback = nullptr;
    mIsVibrating = true;
    mCv.notify_all();
    return generation;
}

void Vibrator::finishVibration(uint64_t generation,
                               const std::shared_ptr<IVibratorCallback>& callback) {
    std::shared_ptr<IVibratorCallback> vibrationCallback, globalCallback;
    {
        std::lock_guard lock(mMutex);
        if (mGeneration != generation) {
            return;
        }
        stopEffectLocked();
        globalCallback = std::move(mGlobalVibrationCallback);
        mIsVibrating = false;
        mGlobalVibrationCallback = nullptr;
        if (mVibrationCallback == callback) {
            vibrationCallback = std::move(mVibrationCallback);
            mVibrationCallback = nullptr;
        }
    }
    notifyCallbacks(vibrationCallback, globalCallback);
}

bool Vibrator::waitForDuration(uint64_t generation, int32_t durationMs) {
    if (durationMs <= 0) {
        std::lock_guard lock(mMutex);
        return mGeneration == generation;
    }

    std::unique_lock<std::mutex> lock(mMutex);
    return !mCv.wait_for(lock, std::chrono::milliseconds(durationMs), [this, generation]() {
        ::android::base::ScopedLockAssertion lockAssertion(mMutex);
        return mGeneration != generation;
    });
}

void Vibrator::notifyCallbacks(const std::shared_ptr<IVibratorCallback>& callback,
                               const std::shared_ptr<IVibratorCallback>& globalCallback) {
    if (callback) {
        LOG(VERBOSE) << "notifying callback onComplete";
        if (!callback->onComplete().isOk()) {
            LOG(ERROR) << "failed to call onComplete";
        }
    }
    if (globalCallback) {
        LOG(VERBOSE) << "notifying global callback onComplete";
        if (!globalCallback->onComplete().isOk()) {
            LOG(ERROR) << "failed to call onComplete";
        }
    }
}

void Vibrator::notifyCallbacksAsync(std::shared_ptr<IVibratorCallback> callback,
                                    std::shared_ptr<IVibratorCallback> globalCallback) {
    if (!callback && !globalCallback) {
        return;
    }

    std::thread([callback = std::move(callback),
                 globalCallback = std::move(globalCallback)]() {
        notifyCallbacks(callback, globalCallback);
    }).detach();
}

void Vibrator::setGlobalVibrationCallback(const std::shared_ptr<IVibratorCallback>& callback) {
    std::shared_ptr<IVibratorCallback> immediateCallback = nullptr;
    {
        std::lock_guard lock(mMutex);
        if (mIsVibrating) {
            mGlobalVibrationCallback = callback;
        } else {
            immediateCallback = callback;
        }
    }
    if (immediateCallback) {
        notifyCallbacksAsync(nullptr, std::move(immediateCallback));
    }
}

ndk::ScopedAStatus Vibrator::getCapabilities(int32_t* _aidl_return) {
    LOG(VERBOSE) << "getCapabilities";
    std::lock_guard lock(mMutex);
    if (mCapabilities == 0) {
        int32_t version;
        if (!getInterfaceVersion(&version).isOk()) {
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_STATE));
        }

        mCapabilities = IVibrator::CAP_ON_CALLBACK | IVibrator::CAP_PERFORM_CALLBACK |
                        IVibrator::CAP_AMPLITUDE_CONTROL | IVibrator::CAP_COMPOSE_EFFECTS |
                        IVibrator::CAP_ALWAYS_ON_CONTROL;

        if (mCachedResonantFrequency > 0.0f) {
            mCapabilities |= IVibrator::CAP_GET_RESONANT_FREQUENCY;
        }

        if (mCachedQFactor > 0.0f) {
            mCapabilities |= IVibrator::CAP_GET_Q_FACTOR;
        }

        if (version >= 3) {
            mCapabilities |= IVibrator::CAP_PERFORM_VENDOR_EFFECTS;
        }
    }

    *_aidl_return = mCapabilities;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::off() {
    LOG(VERBOSE) << "off";
    std::shared_ptr<IVibratorCallback> callback, globalCallback;
    {
        std::lock_guard lock(mMutex);
        ++mGeneration;
        callback = std::move(mVibrationCallback);
        globalCallback = std::move(mGlobalVibrationCallback);
        mIsVibrating = false;
        mVibrationCallback = nullptr;
        mGlobalVibrationCallback = nullptr;
        stopEffectLocked();
        mCv.notify_all();
    }

    notifyCallbacksAsync(std::move(callback), std::move(globalCallback));
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::on(int32_t timeoutMs,
                                const std::shared_ptr<IVibratorCallback>& callback) {
    LOG(VERBOSE) << "on for " << timeoutMs << "ms";

    std::shared_ptr<IVibratorCallback> prevCallback, prevGlobalCallback;
    uint64_t generation = 0;
    {
        std::lock_guard lock(mMutex);
        generation = beginVibrationLocked(callback, &prevCallback, &prevGlobalCallback);
        if (timeoutMs > 0) {
            if (!uploadEffectLocked(timeoutMs, mCurrentAmplitude)) {
                LOG(VERBOSE) << "failed to upload on effect (no device?)";
            } else {
                playEffectLocked(mLastEffectId);
            }
        }
    }

    notifyCallbacksAsync(std::move(prevCallback), std::move(prevGlobalCallback));

    std::thread([timeoutMs, generation, callback, sharedThis = this->ref<Vibrator>()] {
        LOG(VERBOSE) << "dispatch thread waiting " << timeoutMs << "ms";
        if (!sharedThis || !sharedThis->waitForDuration(generation, timeoutMs)) {
            return;
        }
        sharedThis->finishVibration(generation, callback);
    }).detach();

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::perform(Effect effect, EffectStrength strength,
                                     const std::shared_ptr<IVibratorCallback>& callback,
                                     int32_t* _aidl_return) {
    LOG(VERBOSE) << "perform effect=" << toString(effect) << " strength=" << toString(strength);

    std::vector<Effect> supported;
    getSupportedEffects(&supported);
    if (std::find(supported.begin(), supported.end(), effect) == supported.end()) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }
    if (strength != EffectStrength::LIGHT && strength != EffectStrength::MEDIUM &&
        strength != EffectStrength::STRONG) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }

    int32_t durationMs = getEffectDurationMs(effect);
    float amplitude = getAmplitudeForStrength(strength);

    std::shared_ptr<IVibratorCallback> prevCallback, prevGlobalCallback;
    uint64_t generation = 0;
    {
        std::lock_guard lock(mMutex);
        generation = beginVibrationLocked(callback, &prevCallback, &prevGlobalCallback);
    }

    notifyCallbacksAsync(std::move(prevCallback), std::move(prevGlobalCallback));

    std::thread([effect, durationMs, amplitude, generation, callback,
                 sharedThis = this->ref<Vibrator>()] {
        if (!sharedThis) {
            return;
        }

        auto runPulse = [&](int32_t pulseMs) -> bool {
            {
                std::lock_guard lock(sharedThis->mMutex);
                if (sharedThis->mGeneration != generation) {
                    return false;
                }
                if (sharedThis->uploadEffectLocked(pulseMs, amplitude)) {
                    sharedThis->playEffectLocked(sharedThis->mLastEffectId);
                }
            }
            if (!sharedThis->waitForDuration(generation, pulseMs)) {
                return false;
            }
            {
                std::lock_guard lock(sharedThis->mMutex);
                if (sharedThis->mGeneration != generation) {
                    return false;
                }
                sharedThis->stopEffectLocked();
            }
            return true;
        };

        if (effect == Effect::DOUBLE_CLICK) {
            int32_t singleDuration = durationMs / 3;
            int32_t gapDuration = durationMs - 2 * singleDuration;

            if (!runPulse(singleDuration)) {
                return;
            }
            if (!sharedThis->waitForDuration(generation, gapDuration)) {
                return;
            }
            if (!runPulse(singleDuration)) {
                return;
            }
        } else {
            if (!runPulse(durationMs)) {
                return;
            }
        }

        sharedThis->finishVibration(generation, callback);
    }).detach();

    *_aidl_return = durationMs;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::performVendorEffect(
        const VendorEffect& effect, const std::shared_ptr<IVibratorCallback>& callback) {
    LOG(VERBOSE) << "performVendorEffect";

    int32_t capabilities = 0;
    if (!getCapabilities(&capabilities).isOk()) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_STATE);
    }
    if ((capabilities & IVibrator::CAP_PERFORM_VENDOR_EFFECTS) == 0) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }

    EffectStrength strength = effect.strength;
    if (strength != EffectStrength::LIGHT && strength != EffectStrength::MEDIUM &&
        strength != EffectStrength::STRONG) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }
    float scale = effect.scale;
    if (scale < 0) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }
    float vendorScale = effect.vendorScale;
    if (vendorScale < 0) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }

    int32_t durationMs = 0;
    if (!effect.vendorData.getInt("DURATION_MS", &durationMs) || durationMs <= 0) {
        return ndk::ScopedAStatus::fromServiceSpecificError(kErrorInvalidDuration);
    }

    float amplitude = getAmplitudeForStrength(strength);
    if (scale > 0) {
        amplitude *= scale;
    }
    if (vendorScale > 0) {
        amplitude *= vendorScale;
    }
    if (amplitude > 1.0f) {
        amplitude = 1.0f;
    }

    std::shared_ptr<IVibratorCallback> prevCallback, prevGlobalCallback;
    uint64_t generation = 0;
    {
        std::lock_guard lock(mMutex);
        generation = beginVibrationLocked(callback, &prevCallback, &prevGlobalCallback);
        if (uploadEffectLocked(durationMs, amplitude)) {
            playEffectLocked(mLastEffectId);
        }
    }

    notifyCallbacksAsync(std::move(prevCallback), std::move(prevGlobalCallback));

    std::thread([durationMs, generation, callback, sharedThis = this->ref<Vibrator>()] {
        if (!sharedThis || !sharedThis->waitForDuration(generation, durationMs)) {
            return;
        }
        sharedThis->finishVibration(generation, callback);
    }).detach();

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedEffects(std::vector<Effect>* _aidl_return) {
    *_aidl_return = {
            Effect::CLICK, Effect::DOUBLE_CLICK, Effect::TICK,         Effect::THUD,
            Effect::POP,   Effect::HEAVY_CLICK,  Effect::TEXTURE_TICK,
    };
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::setAmplitude(float amplitude) {
    LOG(VERBOSE) << "setAmplitude " << amplitude;
    if (amplitude <= 0.0f || amplitude > 1.0f) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_ILLEGAL_ARGUMENT));
    }

    int32_t capabilities = 0;
    if (!getCapabilities(&capabilities).isOk()) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_STATE);
    }
    if (mExternalControlEnabled) {
        if (!(capabilities & IVibrator::CAP_EXTERNAL_AMPLITUDE_CONTROL)) {
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
        }
    } else {
        if (!(capabilities & IVibrator::CAP_AMPLITUDE_CONTROL)) {
            return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
        }
    }

    std::lock_guard lock(mMutex);
    mCurrentAmplitude = amplitude;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::setExternalControl(bool enabled) {
    LOG(VERBOSE) << "setExternalControl " << enabled;

    int32_t capabilities = 0;
    if (!getCapabilities(&capabilities).isOk()) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_STATE);
    }
    if (!(capabilities & IVibrator::CAP_EXTERNAL_CONTROL)) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }

    if (!enabled) {
        std::lock_guard lock(mMutex);
        ++mGeneration;
        mIsVibrating = false;
        stopEffectLocked();
        mCv.notify_all();
    }
    mExternalControlEnabled = enabled;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getCompositionDelayMax(int32_t* maxDelayMs) {
    *maxDelayMs = kComposeDelayMaxMs;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getCompositionSizeMax(int32_t* maxSize) {
    *maxSize = kComposeSizeMax;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedPrimitives(std::vector<CompositePrimitive>* supported) {
    *supported = {
            CompositePrimitive::NOOP,       CompositePrimitive::CLICK,
            CompositePrimitive::THUD,       CompositePrimitive::SPIN,
            CompositePrimitive::QUICK_RISE, CompositePrimitive::SLOW_RISE,
            CompositePrimitive::QUICK_FALL, CompositePrimitive::LIGHT_TICK,
            CompositePrimitive::LOW_TICK,
    };
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getPrimitiveDuration(CompositePrimitive primitive,
                                                  int32_t* durationMs) {
    std::vector<CompositePrimitive> supported;
    getSupportedPrimitives(&supported);
    if (std::find(supported.begin(), supported.end(), primitive) == supported.end()) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
    }
    *durationMs = getPrimitiveDurationMs(primitive);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::compose(const std::vector<CompositeEffect>& composite,
                                     const std::shared_ptr<IVibratorCallback>& callback) {
    if (composite.size() > static_cast<size_t>(kComposeSizeMax)) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
    }

    std::vector<CompositePrimitive> supported;
    getSupportedPrimitives(&supported);

    for (const auto& e : composite) {
        if (e.delayMs > kComposeDelayMaxMs) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
        }
        if (e.scale < 0.0f || e.scale > 1.0f) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_ARGUMENT);
        }
        if (std::find(supported.begin(), supported.end(), e.primitive) == supported.end()) {
            return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
        }
    }

    std::shared_ptr<IVibratorCallback> prevCallback, prevGlobalCallback;
    uint64_t generation = 0;
    {
        std::lock_guard lock(mMutex);
        generation = beginVibrationLocked(callback, &prevCallback, &prevGlobalCallback);
    }

    notifyCallbacksAsync(std::move(prevCallback), std::move(prevGlobalCallback));

    std::thread([composite, generation, callback, sharedThis = this->ref<Vibrator>()] {
        if (!sharedThis) {
            return;
        }

        LOG(VERBOSE) << "starting compose on thread";

        for (const auto& e : composite) {
            if (e.delayMs > 0) {
                if (!sharedThis->waitForDuration(generation, e.delayMs)) {
                    return;
                }
            }

            if (e.primitive == CompositePrimitive::NOOP) {
                continue;
            }

            int32_t durationMs = sharedThis->getPrimitiveDurationMs(e.primitive);

            LOG(VERBOSE) << "compose primitive=" << static_cast<int>(e.primitive)
                         << " duration=" << durationMs << "ms scale=" << e.scale;

            {
                std::lock_guard lock(sharedThis->mMutex);
                if (sharedThis->mGeneration != generation) {
                    return;
                }
                float amplitude = e.scale > 0.0f ? e.scale * sharedThis->mCurrentAmplitude : 0.0f;
                if (sharedThis->uploadEffectLocked(durationMs, amplitude)) {
                    sharedThis->playEffectLocked(sharedThis->mLastEffectId);
                }
            }

            if (!sharedThis->waitForDuration(generation, durationMs)) {
                return;
            }

            {
                std::lock_guard lock(sharedThis->mMutex);
                if (sharedThis->mGeneration != generation) {
                    return;
                }
                sharedThis->stopEffectLocked();
            }
        }

        sharedThis->finishVibration(generation, callback);
    }).detach();

    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getSupportedAlwaysOnEffects(std::vector<Effect>* _aidl_return) {
    return getSupportedEffects(_aidl_return);
}

ndk::ScopedAStatus Vibrator::alwaysOnEnable(int32_t id, Effect effect, EffectStrength strength) {
    std::vector<Effect> effects;
    getSupportedAlwaysOnEffects(&effects);

    if (std::find(effects.begin(), effects.end(), effect) == effects.end()) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_UNSUPPORTED_OPERATION);
    }

    LOG(VERBOSE) << "enabling always-on ID " << id << " with " << toString(effect) << "/"
                 << toString(strength);
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::alwaysOnDisable(int32_t id) {
    LOG(VERBOSE) << "disabling always-on ID " << id;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getResonantFrequency(float* resonantFreqHz) {
    int32_t capabilities = 0;
    if (!getCapabilities(&capabilities).isOk()) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_STATE);
    }
    if (!(capabilities & IVibrator::CAP_GET_RESONANT_FREQUENCY)) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }

    *resonantFreqHz = mCachedResonantFrequency;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getQFactor(float* qFactor) {
    int32_t capabilities = 0;
    if (!getCapabilities(&capabilities).isOk()) {
        return ndk::ScopedAStatus::fromExceptionCode(EX_ILLEGAL_STATE);
    }
    if (!(capabilities & IVibrator::CAP_GET_Q_FACTOR)) {
        return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
    }

    *qFactor = mCachedQFactor;
    return ndk::ScopedAStatus::ok();
}

ndk::ScopedAStatus Vibrator::getFrequencyResolution(float* freqResolutionHz) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getFrequencyMinimum(float* freqMinimumHz) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getBandwidthAmplitudeMap(std::vector<float>* _aidl_return) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getPwlePrimitiveDurationMax(int32_t* durationMs) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getPwleCompositionSizeMax(int32_t* maxSize) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getSupportedBraking(std::vector<Braking>* supported) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::composePwle(const std::vector<PrimitivePwle>& composite,
                                         const std::shared_ptr<IVibratorCallback>& callback) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getFrequencyToOutputAccelerationMap(
        std::vector<FrequencyAccelerationMapEntry>* _aidl_return) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getPwleV2PrimitiveDurationMaxMillis(int32_t* maxDurationMs) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getPwleV2PrimitiveDurationMinMillis(int32_t* minDurationMs) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::getPwleV2CompositionSizeMax(int32_t* maxSize) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

ndk::ScopedAStatus Vibrator::composePwleV2(const CompositePwleV2& composite,
                                           const std::shared_ptr<IVibratorCallback>& callback) {
    return ndk::ScopedAStatus(AStatus_fromExceptionCode(EX_UNSUPPORTED_OPERATION));
}

}  // namespace vibrator
}  // namespace hardware
}  // namespace android
}  // namespace aidl
