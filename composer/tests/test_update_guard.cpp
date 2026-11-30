// Rotation trust region and finite-solution rejection.

#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <limits>

#include "rvio2/update_guard.h"

namespace {

int failures = 0;

void expect(const char* label, bool condition) {
    if (condition)
        return;
    std::fprintf(stderr, "FAIL %s\n", label);
    ++failures;
}

void expect_near(const char* label, float actual, float expected,
                 float tolerance = 1e-5f) {
    if (std::fabs(actual - expected) <= tolerance)
        return;
    std::fprintf(stderr, "FAIL %s: got %.6f, expected %.6f\n", label, actual,
                 expected);
    ++failures;
}

float norm3(const float v[3]) {
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

}  // namespace

int main() {
    const float limit = 5.0f * static_cast<float>(M_PI) / 180.0f;

    {
        float small[3] = {0.001f, -0.002f, 0.0005f};
        float original = -1.0f;
        expect("small step is untouched",
               !rvio2::clamp_rotation_step(small, limit, &original));
        expect_near("original angle not reported", original, -1.0f);
    }

    {
        const float degrees = 62.3f;
        const float radians = static_cast<float>(M_PI) / 180.0f;
        float step[3] = {degrees * radians * 0.6f, 0.0f,
                         degrees * radians * 0.8f};
        const float before[3] = {step[0], step[1], step[2]};
        float original = 0.0f;
        expect("large step is clamped",
               rvio2::clamp_rotation_step(step, limit, &original));
        expect_near("clamped to the limit", norm3(step), limit);
        expect_near("reports the original angle", original, 62.3f, 1e-2f);
        expect_near("direction x preserved", step[0] / norm3(step),
                    before[0] / norm3(before), 1e-6f);
        expect_near("direction z preserved", step[2] / norm3(step),
                    before[2] / norm3(before), 1e-6f);
    }

    {
        float step[3] = {limit, 0.0f, 0.0f};
        expect("step exactly at the limit is untouched",
               !rvio2::clamp_rotation_step(step, limit));
    }

    for (float disabled : {0.0f, -1.0f}) {
        float step[3] = {10.0f, -20.0f, 30.0f};
        const float before[3] = {step[0], step[1], step[2]};
        expect("non-positive limit disables the guard",
               !rvio2::clamp_rotation_step(step, disabled));
        expect_near("x unchanged", step[0], before[0]);
        expect_near("y unchanged", step[1], before[1]);
        expect_near("z unchanged", step[2], before[2]);
    }

    {
        const float finite_values[4] = {0.1f, -0.2f, 0.0f, 1.0f};
        expect("finite correction is accepted",
               rvio2::finite_correction(finite_values, 4));

        float non_finite[4] = {0.1f, std::numeric_limits<float>::quiet_NaN(),
                               0.0f, 1.0f};
        expect("NaN correction is rejected",
               !rvio2::finite_correction(non_finite, 4));

        non_finite[1] = 0.0f;
        non_finite[2] = std::numeric_limits<float>::infinity();
        expect("infinite correction is rejected",
               !rvio2::finite_correction(non_finite, 4));
    }

    if (failures) {
        std::fprintf(stderr, "%d update-guard check(s) failed\n", failures);
        return 1;
    }
    std::printf("update guard: all checks passed\n");
    return 0;
}
