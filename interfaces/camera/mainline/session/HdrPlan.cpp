/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#include "session/HdrPlan.h"

#include <algorithm>
#include <cmath>
#include <iterator>

namespace aidl::android::hardware::camera::mainline {

namespace {

// Raw frames to merge, with little noise and with a lot of it.
constexpr double kFrames = 8.0;
constexpr double kMostFrames = 10.0;
// Gain from which on there are more of them.
constexpr double kNoisyGain = 8.0;
// Less than this share of the image may be too bright: a reflection.
constexpr double kFewSaturated = 0.0005;
// What can be the reference, and how much light is too much for it: the longest one that
// shows everything is, as there is noise where something moved.
struct Reference {
    double exposure;
    double most;
};
constexpr Reference kReferences[] = {{1.0 / 16, 1e9}, {1.0 / 8, 6.0}, {1.0 / 4, 3.0}};
constexpr int kReferenceCount = std::size(kReferences);
constexpr double kShortest = kReferences[0].exposure;
// More frames for what is too bright for an ordinary one, and room above that.
constexpr int kMoreShort = 2;
constexpr double kHeadroom = 1.25;
// For the shadows. The sensor takes them at its usual frame rate, so in the dark they are
// like ordinary frames.
constexpr double kLong[] = {4.0, 2.0};
constexpr int kLongCount = std::size(kLong);

// Frames it takes at most until one has an exposure that the sensor was told.
constexpr int kDelay = 4;

int CountFrames(double gain) {
    return static_cast<int>(std::lround(std::clamp(
            kFrames + 2.0 * std::log2(std::max(gain, 1.0) / kNoisyGain), kFrames, kMostFrames)));
}

}  // namespace

HdrPlan::HdrPlan(double saturated, double gain, double digital_gain)
    : frames_(CountFrames(gain * digital_gain)),
      digital_gain_(digital_gain),
      short_(saturated > kFewSaturated) {
    if (short_) {
        AskForReferences();
        // It takes a while until the sensor knows about more than these.
        exposures_.push_back(kLong[0]);
        return;
    }
    planned_ = true;
    for (int i = 0; i < frames_; ++i) exposures_.push_back(kLong[i % kLongCount]);
}

void HdrPlan::AskForReferences() {
    first_ = static_cast<int>(exposures_.size());
    for (const Reference& reference : kReferences) exposures_.push_back(reference.exposure);
}

void HdrPlan::PlanRest(double brightest) {
    if (planned_) return;
    planned_ = true;
    const double exposure = std::clamp(1.0 / (kHeadroom * brightest), kShortest, 0.5);
    exposures_.insert(exposures_.end(), kMoreShort, exposure);
    // From the reference on they all count, and so does the long one.
    const int rest = frames_ - (kReferenceCount - reference_) - 1 - kMoreShort;
    for (int i = 0; i < rest; ++i) exposures_.push_back(kLong[(i + 1) % kLongCount]);
}

HdrPlan::Use HdrPlan::Next(int index, const std::function<double()>& brightest) {
    Use use = Use::kMerge;
    if (short_ && !has_reference_) {
        use = Use::kSkip;
        const int now = index - first_;
        if (index >= 0 && now >= 0 && now < kReferenceCount) {
            if (now == 0) {
                const double light = brightest();
                reference_ = 0;
                while (reference_ + 1 < kReferenceCount &&
                       light <= kReferences[reference_ + 1].most) {
                    ++reference_;
                }
                PlanRest(light);
            }
            // Without the first one there is no telling how short it has to be.
            has_reference_ = now >= reference_;
            if (has_reference_) {
                PlanRest(1.0 / kReferences[now].exposure);
                use = Use::kReference;
            }
        }
    } else if (merged_ == 0 && brightest() * digital_gain_ > 1.0) {
        // The sensor shows more than the image: any frame does.
        has_reference_ = true;
        use = Use::kReference;
    }
    merged_ += use != Use::kSkip;
    const int end = static_cast<int>(exposures_.size()) - 1;
    // The last ones may get lost, after which there are ordinary ones again. There also are
    // some while the sensor does not know yet about those that were added.
    ordinary_ = index < 0 && last_ >= 0 ? ordinary_ + 1 : 0;
    const bool ended = index == end || (ordinary_ > 0 && last_ >= end - 1) || ordinary_ > kDelay;
    last_ = std::max(last_, index);
    if (!ended && merged_ < frames_) return use;
    if (short_ && !has_reference_ && !retried_) {
        // They all got lost, which does not happen twice.
        retried_ = true;
        AskForReferences();
    } else {
        done_ = true;
    }
    return use;
}

}  // namespace aidl::android::hardware::camera::mainline
