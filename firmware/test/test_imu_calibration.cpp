#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "imu/imu_calibration.h"

namespace {

struct Source : imu::calib::SampleSource {
    int64_t now = 0;
    float accel[3] = {0.f, 0.f, 1.f};
    float gyro[3] = {1.f, 2.f, 3.f};
    int accel_calls = 0;
    int motion_at_call = -1;
    bool unstable = false;

    bool waitAccel(float out[3]) override {
        ++accel_calls;
        ++now;
        if (motion_at_call >= 0 && accel_calls >= motion_at_call) {
            const float moving[3] = {2.f, 0.f, 0.f};
            std::memcpy(out, moving, sizeof(moving));
            return true;
        }
        if (unstable && (accel_calls % 2) == 0) {
            const float alternate[3] = {1.f, 0.f, 0.f};
            std::memcpy(out, alternate, sizeof(alternate));
        } else {
            std::memcpy(out, accel, sizeof(accel));
        }
        return true;
    }

    bool waitGyro(float out[3]) override {
        ++now;
        std::memcpy(out, gyro, sizeof(gyro));
        return true;
    }

    void sleepMs(uint32_t ms) override { now += ms; }
    int64_t nowMs() const override { return now; }
};

void expect(bool condition, const char* message) {
    if (!condition) {
        std::printf("FAILED: %s\n", message);
        std::exit(1);
    }
}

}  // namespace

int main() {
    using namespace imu::calib;

    Source still;
    Bias bias;
    Status status = run(still, &bias);
    expect(status == Status::Ok, "still source calibrates");
    expect(std::fabs(bias.accel_g[0]) < 0.001f, "x bias near zero");
    expect(std::fabs(bias.accel_g[1]) < 0.001f, "y bias near zero");
    expect(std::fabs(bias.accel_g[2]) < 0.001f, "gravity removed from z");
    expect(std::fabs(bias.gyro_dps[0] - 1.f) < 0.001f, "gyro x bias");
    expect(std::fabs(bias.gyro_dps[2] - 3.f) < 0.001f, "gyro z bias");

    Source moving;
    moving.unstable = true;
    status = run(moving, &bias);
    expect(status == Status::SettleMotion, "unstable settle aborts");

    Source moving_during_acquire;
    moving_during_acquire.motion_at_call = 12;
    status = run(moving_during_acquire, &bias);
    expect(status == Status::AcquireMotion, "motion during acquisition aborts");

    Bias tilted;
    tilted.accel_g[0] = 0.5f;
    tilted.accel_g[1] = 0.5f;
    tilted.accel_g[2] = 0.707f;
    tilted.gyro_dps[0] = 1.f;
    expect(!plausible(tilted), "large accel bias is implausible");

    Bias nan_bias;
    nan_bias.accel_g[0] = std::nanf("");
    expect(!plausible(nan_bias), "NaN bias is implausible");

    Bias stored;
    stored.accel_g[2] = 0.012f;
    stored.gyro_dps[0] = -0.4f;
    expect(plausible(stored), "stored bias is plausible");

    const Outcome restored = resolve(Status::AcquireMotion, tilted, true, stored);
    expect(restored.used_stored, "stored bias restores after a failed run");
    expect(restored.bias == &stored, "restored pointer targets stored bias");
    expect(restored.status == Status::AcquireMotion, "fresh failure status kept");

    const Outcome zero = resolve(Status::SettleMotion, tilted, false, stored);
    expect(!zero.used_stored, "no stored calibration");
    expect(isZero(*zero.bias), "fallback bias is zero");

    float gyro[3] = {1.f, 2.f, 3.f};
    float accel[3] = {0.f, 0.f, 1.f};
    apply(stored, gyro, accel);
    expect(std::fabs(gyro[0] - 1.4f) < 1e-5f, "gyro bias is subtracted");
    expect(std::fabs(accel[2] - 0.988f) < 1e-5f, "accel bias is subtracted");

    expect(std::strcmp(statusName(Status::NoGravityAxis), "NoGravityAxis") == 0,
           "status name");

    std::printf("imu_calibration: ok\n");
    return 0;
}
