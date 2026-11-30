// Static-initialization policy.
//
// R-VIO2 estimates the initial gravity direction and gyro bias from a window
// of image intervals that are declared stationary. Testing only one interval
// is not sufficient: a slowly rotating device can pass every 4 ms interval
// while accumulating several degrees over the whole window, and its mean rate
// then becomes a permanent bias in every propagated step.
//
// This header contains the decision only, with no Eigen or OpenCV dependency.

#ifndef RVIO2_STATIC_INIT_H
#define RVIO2_STATIC_INIT_H

#include <cmath>

namespace rvio2 {

struct StaticInitPolicy {
    float max_window_rotation_deg = 1.0f;  // accumulated over the window
    float max_mean_rate_dps = 1.0f;        // larger means motion, not bias
    float max_accel_deviation = 1.0f;      // | |mean accel| - g |, m/s^2
    float timeout_s = 5.0f;                // initialize flagged after this
};

struct StaticInitSample {
    bool interval_static = false;
    bool has_window = false;
    float window_seconds = 0.0f;
    float window_rotation_deg = 0.0f;
    float mean_rate_dps = 0.0f;
    float mean_accel = 0.0f;
    float elapsed_seconds = 0.0f;
};

enum class StaticInitAction {
    Wait,
    Reset,
    Commit,
    CommitUnverified,
};

inline const char* to_string(StaticInitAction action) {
    switch (action) {
        case StaticInitAction::Wait: return "wait";
        case StaticInitAction::Reset: return "reset";
        case StaticInitAction::Commit: return "commit";
        case StaticInitAction::CommitUnverified: return "commit-unverified";
    }
    return "unknown";
}

// `min_static_s` is INI.nStaticInitTime; zero disables the requirement and
// initializes from the first interval. `gravity` <= 0 disables the accelerometer
// magnitude check.
inline StaticInitAction decide(const StaticInitPolicy& policy,
                               const StaticInitSample& sample,
                               float min_static_s,
                               float gravity) {
    if (min_static_s <= 0.0f) {
        return (sample.has_window && sample.interval_static)
                   ? StaticInitAction::Commit
                   : StaticInitAction::CommitUnverified;
    }

    if (!sample.interval_static) {
        // Never commit a partial window: motion invalidates what it contains.
        return sample.elapsed_seconds >= policy.timeout_s
                   ? StaticInitAction::CommitUnverified
                   : StaticInitAction::Reset;
    }

    if (!sample.has_window || sample.window_seconds < min_static_s)
        return StaticInitAction::Wait;

    const bool passes =
        sample.window_rotation_deg <= policy.max_window_rotation_deg &&
        sample.mean_rate_dps <= policy.max_mean_rate_dps &&
        (gravity <= 0.0f ||
         std::fabs(sample.mean_accel - gravity) <= policy.max_accel_deviation);

    if (passes)
        return StaticInitAction::Commit;

    return sample.elapsed_seconds >= policy.timeout_s
               ? StaticInitAction::CommitUnverified
               : StaticInitAction::Reset;
}

}  // namespace rvio2

#endif
