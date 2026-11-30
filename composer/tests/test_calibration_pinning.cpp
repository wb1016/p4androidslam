// Seed-centred calibration prior: the residual measures motion away from the
// configured mount, not from the current (possibly already drifted) estimate.

#include <cmath>
#include <cstdio>

#include "rvio2/calib_prior.h"

namespace {

int failures = 0;

void expect_near(const char* label, double actual, double expected,
                 double tolerance = 1e-9) {
    if (std::fabs(actual - expected) <= tolerance)
        return;
    std::fprintf(stderr, "FAIL %s: got %.9f, expected %.9f\n", label, actual,
                 expected);
    ++failures;
}

void yaw_quaternion(double degrees, double quaternion[4]) {
    const double half = degrees * M_PI / 360.0;
    quaternion[0] = 0.0;
    quaternion[1] = 0.0;
    quaternion[2] = std::sin(half);
    quaternion[3] = std::cos(half);
}

}  // namespace

int main() {
    const double identity[4] = {0.0, 0.0, 0.0, 1.0};
    const double seed_t[3] = {0.01, -0.02, 0.03};
    const double seed_td = 0.0002;

    double residual[7];

    expect_near("prior disabled when a sigma is zero",
                rvio2::calibration_prior_residual(
                    identity, seed_t, seed_td, identity, seed_t, seed_td,
                    0.0, 1e-3, 1e-6, residual) ? 1.0 : 0.0,
                0.0);

    expect_near("zero residual at the seed",
                rvio2::calibration_prior_residual(
                    identity, seed_t, seed_td, identity, seed_t, seed_td,
                    0.001, 0.001, 0.000001, residual) ? 1.0 : 0.0,
                1.0);
    for (int i = 0; i < 7; ++i)
        expect_near("seed residual component", residual[i], 0.0);

    double drifted_q[4];
    yaw_quaternion(10.0, drifted_q);
    const double drifted_t[3] = {0.02, -0.02, 0.03};
    const double drifted_td = 0.0003;

    if (!rvio2::calibration_prior_residual(identity, seed_t, seed_td,
                                            drifted_q, drifted_t, drifted_td,
                                            0.001, 0.001, 0.000001,
                                            residual)) {
        std::fprintf(stderr, "FAIL prior unexpectedly disabled\n");
        return 1;
    }

    const double angle = std::sqrt(residual[0] * residual[0] +
                                   residual[1] * residual[1] +
                                   residual[2] * residual[2]) * 0.001 *
                         (180.0 / M_PI);
    expect_near("residual recovers the 10 degree drift", angle, 10.0, 1e-6);
    expect_near("rotation is about z", residual[0], 0.0);
    expect_near("rotation is about z", residual[1], 0.0);

    expect_near("translation residual points to the seed", residual[3],
                -0.01 * 1e3, 1e-9);
    expect_near("translation residual y", residual[4], 0.0);
    expect_near("time residual points to the seed", residual[6],
                -0.0001 * 1e6, 1e-9);

    double negated_seed[4] = {-identity[0], -identity[1], -identity[2],
                              -identity[3]};
    double other_residual[7];
    rvio2::calibration_prior_residual(negated_seed, seed_t, seed_td,
                                      drifted_q, drifted_t, drifted_td,
                                      0.001, 0.001, 0.000001, other_residual);
    for (int i = 0; i < 7; ++i)
        expect_near("q and -q give the same residual", other_residual[i],
                    residual[i], 1e-12);

    if (failures) {
        std::fprintf(stderr, "%d calibration prior check(s) failed\n", failures);
        return 1;
    }
    std::printf("calibration pinning: all checks passed\n");
    return 0;
}
