/*
 * SPDX-FileCopyrightText: The LineageOS Project
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include <functional>
#include <vector>

namespace aidl::android::hardware::camera::mainline {

// Which raw frames an HDR photo is made of, and what for. Exposures are relative to that
// of an ordinary frame.
//
// Where that is too bright for the sensor, a shorter exposure is the reference: the photo
// shows what it does, and the others only take the noise away from it. Were it the other
// way round, everything that moved, and all edges as nobody can hold a phone still, would
// leave holes in the sky. How short it has to be is known once the first frame is there.
// The rest is for the noise: a few more of the short ones for the sky, and longer ones for
// the shadows. The less light, the more frames.
class HdrPlan {
  public:
    enum class Use {
        kSkip,
        kReference,
        kMerge,
    };

    // `saturated` is the share of an ordinary frame that is too bright for the sensor,
    // `gain` what that makes of the light, and `digital_gain` what the image gets after it.
    HdrPlan(double saturated, double gain, double digital_gain);

    // All exposures the sensor should be told, in order. Next() may add some.
    const std::vector<double>& exposures() const { return exposures_; }
    // A frame came in, with one of these exposures, or -1 for the ordinary one. `brightest`
    // tells how much light is in the brightest parts of it, where 1 is too much for the
    // sensor in an ordinary one.
    Use Next(int index, const std::function<double()>& brightest);
    // Whether there is nothing more to wait for.
    bool done() const { return done_; }
    // Whether there is a reference other than the ordinary image from before. False as well
    // when none of them came.
    bool has_reference() const { return has_reference_; }

  private:
    void AskForReferences();
    // The exposures after those.
    void PlanRest(double brightest);

    std::vector<double> exposures_;
    const int frames_;
    const double digital_gain_;
    const bool short_;
    int merged_ = 0;
    bool has_reference_ = false;
    bool planned_ = false;
    bool retried_ = false;
    bool done_ = false;
    int last_ = -1;
    // Ordinary frames since that one.
    int ordinary_ = 0;
    // The first exposure that can be the reference, and how many to leave out.
    int first_ = 0;
    int reference_ = 1;
};

}  // namespace aidl::android::hardware::camera::mainline
