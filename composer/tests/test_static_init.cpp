// Static-initialization policy: the whole window must look stationary, not
// just one image interval.

#include <cstdio>
#include <string>

#include "rvio2/static_init.h"

using rvio2::StaticInitAction;
using rvio2::StaticInitPolicy;
using rvio2::StaticInitSample;

namespace {

int failures = 0;

void expect(const std::string& label, StaticInitAction actual,
            StaticInitAction expected) {
    if (actual == expected)
        return;
    std::fprintf(stderr, "FAIL %s: got %s, expected %s\n", label.c_str(),
                 rvio2::to_string(actual), rvio2::to_string(expected));
    ++failures;
}

StaticInitSample window(float seconds, float rotation_deg, float rate_dps,
                        float accel = 9.81f, float elapsed = 1.0f) {
    StaticInitSample sample;
    sample.interval_static = true;
    sample.has_window = seconds > 0.0f;
    sample.window_seconds = seconds;
    sample.window_rotation_deg = rotation_deg;
    sample.mean_rate_dps = rate_dps;
    sample.mean_accel = accel;
    sample.elapsed_seconds = elapsed;
    return sample;
}

}  // namespace

int main() {
    const StaticInitPolicy policy;
    const float minimum = 0.5f;
    const float gravity = 9.81f;

    expect("partial window waits",
           rvio2::decide(policy, window(0.2f, 0.3f, 0.8f), minimum, gravity),
           StaticInitAction::Wait);
    expect("empty window waits",
           rvio2::decide(policy, window(0.0f, 0.0f, 0.0f), minimum, gravity),
           StaticInitAction::Wait);

    expect("stationary window commits",
           rvio2::decide(policy, window(0.5f, 0.4f, 0.8f), minimum, gravity),
           StaticInitAction::Commit);
    expect("threshold boundary commits",
           rvio2::decide(policy, window(0.5f, 1.0f, 1.0f, 9.81f, 0.6f),
                         minimum, gravity),
           StaticInitAction::Commit);

    expect("rotation above the window limit resets",
           rvio2::decide(policy, window(0.5f, 3.12f, 2.69f), minimum, gravity),
           StaticInitAction::Reset);
    expect("rate above the gate resets",
           rvio2::decide(policy, window(0.5f, 0.5f, 1.5f), minimum, gravity),
           StaticInitAction::Reset);
    expect("linear acceleration resets",
           rvio2::decide(policy, window(0.5f, 0.4f, 0.8f, 7.0f), minimum,
                         gravity),
           StaticInitAction::Reset);
    expect("gravity within tolerance commits",
           rvio2::decide(policy, window(0.5f, 0.4f, 0.8f, 10.5f), minimum,
                         gravity),
           StaticInitAction::Commit);

    StaticInitSample moving;
    moving.interval_static = false;
    moving.has_window = true;
    moving.window_seconds = 0.3f;
    moving.window_rotation_deg = 3.0f;
    moving.mean_rate_dps = 12.0f;
    moving.mean_accel = 9.81f;
    moving.elapsed_seconds = 1.0f;
    expect("motion discards the accumulated window",
           rvio2::decide(policy, moving, minimum, gravity),
           StaticInitAction::Reset);

    moving.elapsed_seconds = 6.0f;
    expect("timeout commits but flags the window",
           rvio2::decide(policy, moving, minimum, gravity),
           StaticInitAction::CommitUnverified);

    expect("disabled requirement with a static interval commits",
           rvio2::decide(policy, window(0.004f, 0.1f, 0.5f), 0.0f, gravity),
           StaticInitAction::Commit);
    expect("disabled requirement with motion is flagged",
           rvio2::decide(policy, moving, 0.0f, gravity),
           StaticInitAction::CommitUnverified);

    expect("gravity <= 0 skips only the accelerometer gate",
           rvio2::decide(policy, window(0.5f, 0.4f, 0.8f, 7.0f), minimum, 0.0f),
           StaticInitAction::Commit);
    expect("gravity <= 0 still rejects rotation",
           rvio2::decide(policy, window(0.5f, 4.0f, 0.8f, 7.0f), minimum, 0.0f),
           StaticInitAction::Reset);

    if (failures) {
        std::fprintf(stderr, "%d static-init check(s) failed\n", failures);
        return 1;
    }
    std::printf("static init: all checks passed\n");
    return 0;
}
