// Extrinsic plausibility: the estimate is compared with the configured seed,
// and translation/time-offset limits catch a slow divergence.

#include <cmath>
#include <cstdio>
#include <string>

#include "front/extrinsic_report.h"

namespace {

int failures = 0;

void expect_near(const char* label, double actual, double expected,
                 double tolerance = 1e-6) {
    if (std::fabs(actual - expected) <= tolerance)
        return;
    std::fprintf(stderr, "FAIL %s: got %.6f, expected %.6f\n", label, actual,
                 expected);
    ++failures;
}

void expect(const char* label, bool condition) {
    if (condition)
        return;
    std::fprintf(stderr, "FAIL %s\n", label);
    ++failures;
}

void axis_angle(double degrees, double x, double y, double z, double out[4]) {
    const double norm = std::sqrt(x * x + y * y + z * z);
    const double half = degrees * M_PI / 360.0;
    out[0] = x / norm * std::sin(half);
    out[1] = y / norm * std::sin(half);
    out[2] = z / norm * std::sin(half);
    out[3] = std::cos(half);
}

}  // namespace

int main() {
    const double identity[4] = {0.0, 0.0, 0.0, 1.0};

    expect_near("identity angle", front::quaternion_angle_deg(identity, identity),
                0.0);

    double yaw[4];
    axis_angle(90.0, 0.0, 0.0, 1.0, yaw);
    expect_near("90 degree yaw", front::quaternion_angle_deg(yaw, identity),
                90.0, 1e-9);
    const double negative_yaw[4] = {-yaw[0], -yaw[1], -yaw[2], -yaw[3]};
    expect_near("quaternion sign is irrelevant",
                front::quaternion_angle_deg(negative_yaw, identity), 90.0, 1e-9);

    front::ExtrinsicEstimate healthy;
    const front::ExtrinsicReport clean = front::evaluate_extrinsic(healthy);
    expect_near("healthy seed angle", clean.seed_angle_deg, 0.0);
    expect("healthy estimate has no warnings", clean.warnings.empty());

    double large[4];
    axis_angle(68.5, 0.4, -0.7, -0.3, large);
    front::ExtrinsicEstimate diverged;
    for (int i = 0; i < 4; ++i)
        diverged.q_ci[i] = large[i];
    diverged.t_ci[0] = -0.899;
    diverged.t_ci[1] = -0.147;
    diverged.t_ci[2] = -0.162;
    diverged.td_s = 0.00636;

    const front::ExtrinsicReport suspicious =
        front::evaluate_extrinsic(diverged);
    expect("translation and rotation warnings appear",
           suspicious.warnings.size() >= 2);
    expect_near("translation norm", suspicious.translation_norm_m, 0.92, 0.01);
    expect("time offset below the limit is not warned",
           suspicious.warnings.size() == 2);

    front::ExtrinsicEstimate time_drift;
    time_drift.td_s = -0.064;
    const front::ExtrinsicReport time_report =
        front::evaluate_extrinsic(time_drift);
    expect("time-offset warning alone", time_report.warnings.size() == 1);
    expect("warning contains the measured value",
           time_report.warnings[0].find("64") != std::string::npos);

    // |t_ci| = |R t_ic| is rotation invariant, so a wrong seed cannot hide a
    // large baseline.
    front::ExtrinsicEstimate baseline;
    baseline.t_ci[2] = 0.05;
    const front::ExtrinsicReport first = front::evaluate_extrinsic(baseline);
    baseline.t_ci[0] = 0.05;
    baseline.t_ci[2] = 0.0;
    const front::ExtrinsicReport rotated = front::evaluate_extrinsic(baseline);
    expect_near("baseline norm is rotation invariant", first.translation_norm_m,
                rotated.translation_norm_m, 1e-12);
    expect("5 cm baseline passes", first.warnings.empty());

    if (failures) {
        std::fprintf(stderr, "%d extrinsic check(s) failed\n", failures);
        return 1;
    }
    std::printf("extrinsic report: all checks passed\n");
    return 0;
}
