// Plausibility report for the online camera-IMU extrinsic written next to the
// GT. A filter can remain numerically healthy while its weakly observable
// translation or time offset walks far outside the physical rig envelope, so
// the numbers are checked before they are presented as calibration.
//
// Pure and dependency-free so they can be tested without OpenCV.

#pragma once

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace front {

struct ExtrinsicThresholds {
    double translation_max_m = 0.2;
    double time_offset_max_s = 0.02;
    double seed_angle_max_deg = 45.0;
};

// Quaternions are (x, y, z, w), matching the estimator's internal order.
struct ExtrinsicEstimate {
    double q_ci[4] = {0.0, 0.0, 0.0, 1.0};
    double q_seed[4] = {0.0, 0.0, 0.0, 1.0};
    double t_ci[3] = {0.0, 0.0, 0.0};
    double td_s = 0.0;
    double td_seed_s = 0.0;
};

struct ExtrinsicReport {
    double seed_angle_deg = 0.0;
    double identity_angle_deg = 0.0;
    double translation_norm_m = 0.0;
    double time_offset_abs_s = 0.0;
    std::vector<std::string> warnings;
};

inline double quaternion_angle_deg(const double a[4], const double b[4]) {
    const double dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    double magnitude = std::fabs(dot);
    if (magnitude > 1.0)
        magnitude = 1.0;
    return 2.0 * std::acos(magnitude) * (180.0 / M_PI);
}

inline ExtrinsicReport evaluate_extrinsic(
        const ExtrinsicEstimate& estimate,
        const ExtrinsicThresholds& limits = ExtrinsicThresholds()) {
    static const double identity[4] = {0.0, 0.0, 0.0, 1.0};

    ExtrinsicReport report;
    report.seed_angle_deg =
        quaternion_angle_deg(estimate.q_ci, estimate.q_seed);
    report.identity_angle_deg =
        quaternion_angle_deg(estimate.q_ci, identity);
    report.translation_norm_m =
        std::sqrt(estimate.t_ci[0] * estimate.t_ci[0] +
                  estimate.t_ci[1] * estimate.t_ci[1] +
                  estimate.t_ci[2] * estimate.t_ci[2]);
    report.time_offset_abs_s = std::fabs(estimate.td_s);

    char text[256];
    if (report.translation_norm_m > limits.translation_max_m) {
        std::snprintf(text, sizeof(text),
                      "translation norm %.3f m exceeds the %.2f m mount "
                      "envelope; online extrinsic diverged",
                      report.translation_norm_m, limits.translation_max_m);
        report.warnings.emplace_back(text);
    }
    if (report.time_offset_abs_s > limits.time_offset_max_s) {
        std::snprintf(text, sizeof(text),
                      "time offset %.4f s exceeds %.0f ms; online extrinsic "
                      "diverged",
                      report.time_offset_abs_s,
                      limits.time_offset_max_s * 1e3);
        report.warnings.emplace_back(text);
    }
    if (report.seed_angle_deg > limits.seed_angle_max_deg) {
        std::snprintf(text, sizeof(text),
                      "rotation moved %.1f deg from the configured seed "
                      "(limit %.0f deg); the seed or the visual update is "
                      "wrong",
                      report.seed_angle_deg, limits.seed_angle_max_deg);
        report.warnings.emplace_back(text);
    }
    return report;
}

}  // namespace front
