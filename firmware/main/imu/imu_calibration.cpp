#include "imu_calibration.h"

#include <cmath>
#include <cstring>

#ifdef ESP_PLATFORM
#include <cstdio>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "imu/imu_driver.h"
#include "nvs.h"
#include "sync/time_sync.h"
#endif

namespace imu {
namespace calib {
namespace {

bool withinVector(const float a[3], const float b[3], float epsilon) {
    const float dx = a[0] - b[0];
    const float dy = a[1] - b[1];
    const float dz = a[2] - b[2];
    return dx * dx + dy * dy + dz * dz < epsilon * epsilon;
}

Status waitForStillness(SampleSource& source) {
    float previous[3];
    if (!source.waitAccel(previous)) return Status::SampleTimeout;

    int still_checks = 0;
    // The bound grows with the consecutive-still counter: two quiet checks
    // are enough, while a noisy window still gets the full timeout.
    for (int check = 0; check < kSettleChecks + still_checks; ++check) {
        source.sleepMs(static_cast<uint32_t>(kSettleCheckMs));
        float current[3];
        if (!source.waitAccel(current)) return Status::SampleTimeout;
        if (withinVector(current, previous, kStillEpsG)) {
            if (++still_checks == 2) return Status::Ok;
        } else {
            still_checks = 0;
        }
        std::memcpy(previous, current, sizeof(previous));
    }
    return Status::SettleMotion;
}

Status acquire(SampleSource& source, Bias* out) {
    float reference[3];
    if (!source.waitAccel(reference)) return Status::SampleTimeout;

    const int64_t start_ms = source.nowMs();
    float accel_sum[3] = {0.f, 0.f, 0.f};
    float gyro_sum[3] = {0.f, 0.f, 0.f};
    int64_t count = 0;
    while (source.nowMs() - start_ms < kAcquireMs) {
        float accel[3];
        if (!source.waitAccel(accel)) return Status::SampleTimeout;
        if (!withinVector(accel, reference, kStillEpsG)) return Status::AcquireMotion;
        float gyro[3];
        if (!source.waitGyro(gyro)) return Status::SampleTimeout;
        for (int axis = 0; axis < 3; ++axis) {
            accel_sum[axis] += accel[axis];
            gyro_sum[axis] += gyro[axis];
        }
        ++count;
    }
    if (count == 0) return Status::SampleTimeout;

    Bias bias;
    for (int axis = 0; axis < 3; ++axis) {
        bias.accel_g[axis] = accel_sum[axis] / static_cast<float>(count);
        bias.gyro_dps[axis] = gyro_sum[axis] / static_cast<float>(count);
    }

    // Remove the gravity component from exactly one axis. The device is
    // expected to rest flat; a tilted device has no meaningful accel zero.
    bool removed = false;
    for (int axis = 0; axis < 3 && !removed; ++axis) {
        if (bias.accel_g[axis] > 0.9f) {
            bias.accel_g[axis] -= 1.0f;
            removed = true;
        } else if (bias.accel_g[axis] < -0.9f) {
            bias.accel_g[axis] += 1.0f;
            removed = true;
        }
    }
    if (!removed) return Status::NoGravityAxis;
    if (!plausible(bias)) return Status::Implausible;
    *out = bias;
    return Status::Ok;
}

}  // namespace

const char* statusName(Status status) {
    switch (status) {
        case Status::Ok: return "ok";
        case Status::SettleMotion: return "SettleMotion";
        case Status::AcquireMotion: return "AcquireMotion";
        case Status::NoGravityAxis: return "NoGravityAxis";
        case Status::SampleTimeout: return "SampleTimeout";
        case Status::Implausible: return "Implausible";
    }
    return "unknown";
}

Status run(SampleSource& source, Bias* out) {
    if (!out) return Status::SampleTimeout;
    const Status settled = waitForStillness(source);
    if (settled != Status::Ok) return settled;
    source.sleepMs(static_cast<uint32_t>(kPreAcquireDelayMs));
    return acquire(source, out);
}

bool plausible(const Bias& bias) {
    static const float zero[3] = {0.f, 0.f, 0.f};
    return withinVector(bias.accel_g, zero, kMaxAccelBiasG) &&
           withinVector(bias.gyro_dps, zero, kMaxGyroBiasDps);
}

bool isZero(const Bias& bias) {
    for (int axis = 0; axis < 3; ++axis) {
        if (bias.accel_g[axis] != 0.f || bias.gyro_dps[axis] != 0.f) return false;
    }
    return true;
}

void apply(const Bias& bias, float gyro_dps[3], float accel_g[3]) {
    for (int axis = 0; axis < 3; ++axis) {
        gyro_dps[axis] -= bias.gyro_dps[axis];
        accel_g[axis] -= bias.accel_g[axis];
    }
}

Outcome resolve(Status fresh_status, const Bias& fresh, bool have_stored,
                const Bias& stored) {
    static const Bias zero;
    if (fresh_status == Status::Ok && plausible(fresh)) {
        return Outcome{&fresh, Status::Ok, false};
    }
    if (have_stored && plausible(stored)) {
        return Outcome{&stored, fresh_status, true};
    }
    return Outcome{&zero, fresh_status, false};
}

#ifdef ESP_PLATFORM

namespace {

constexpr const char* kNvsNamespace = "calib";
constexpr uint8_t kNvsVersion = 1;
constexpr size_t kBatch = 32;
constexpr size_t kChipNameBytes = 24;

Bias g_bias;
const char* g_status = "zero:not-run";
char g_status_text[48];

class DriverSource final : public SampleSource {
public:
    explicit DriverSource(ImuDriver& driver) : driver_(driver) {}

    bool waitAccel(float out_g[3]) override {
        ImuSample sample;
        if (!next(&sample)) return false;
        std::memcpy(out_g, sample.accel_g, sizeof(sample.accel_g));
        return true;
    }

    bool waitGyro(float out_dps[3]) override {
        ImuSample sample;
        if (!next(&sample)) return false;
        std::memcpy(out_dps, sample.gyro_dps, sizeof(sample.gyro_dps));
        return true;
    }

    void sleepMs(uint32_t ms) override { vTaskDelay(pdMS_TO_TICKS(ms)); }
    int64_t nowMs() const override { return time_sync::now_mono_ns() / 1'000'000; }

private:
    bool next(ImuSample* out) {
        const int64_t deadline = nowMs() + kSampleWaitMs;
        for (;;) {
            const size_t n = driver_.read(buffer_, kBatch);
            if (n > 0) {
                *out = buffer_[n - 1];
                return true;
            }
            if (nowMs() >= deadline) return false;
            vTaskDelay(pdMS_TO_TICKS(1));
        }
    }

    ImuDriver& driver_;
    ImuSample buffer_[kBatch];
};

}  // namespace

bool loadNvs(const char* chip, Bias* out) {
    if (!chip || !out) return false;
    nvs_handle_t handle;
    if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) != ESP_OK) return false;

    bool valid = false;
    uint8_t version = 0;
    if (nvs_get_u8(handle, "ver", &version) == ESP_OK && version == kNvsVersion) {
        char stored_chip[kChipNameBytes] = {};
        size_t chip_len = sizeof(stored_chip);
        if (nvs_get_str(handle, "chip", stored_chip, &chip_len) == ESP_OK &&
            std::strcmp(stored_chip, chip) == 0) {
            Bias bias;
            size_t accel_len = sizeof(bias.accel_g);
            size_t gyro_len = sizeof(bias.gyro_dps);
            if (nvs_get_blob(handle, "abias", bias.accel_g, &accel_len) == ESP_OK &&
                accel_len == sizeof(bias.accel_g) &&
                nvs_get_blob(handle, "gbias", bias.gyro_dps, &gyro_len) == ESP_OK &&
                gyro_len == sizeof(bias.gyro_dps) && plausible(bias) && !isZero(bias)) {
                *out = bias;
                valid = true;
            }
        }
    }
    nvs_close(handle);
    return valid;
}

bool saveNvs(const char* chip, const Bias& bias) {
    if (!chip) return false;
    nvs_handle_t handle;
    if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) return false;
    const bool ok =
        nvs_set_u8(handle, "ver", kNvsVersion) == ESP_OK &&
        nvs_set_str(handle, "chip", chip) == ESP_OK &&
        nvs_set_blob(handle, "abias", bias.accel_g, sizeof(bias.accel_g)) == ESP_OK &&
        nvs_set_blob(handle, "gbias", bias.gyro_dps, sizeof(bias.gyro_dps)) == ESP_OK &&
        nvs_commit(handle) == ESP_OK;
    nvs_close(handle);
    return ok;
}

const char* calibrate(ImuDriver& driver, const char* trigger) {
    const char* chip = driver.name();
    Bias stored;
    const bool have_stored = loadNvs(chip, &stored);

    Bias fresh;
    DriverSource source(driver);
    const Status status = run(source, &fresh);
    const Outcome outcome = resolve(status, fresh, have_stored, stored);
    g_bias = *outcome.bias;

    if (status == Status::Ok) {
        g_status = trigger;
        if (!saveNvs(chip, fresh)) {
            std::printf("[calib] warning: could not persist the new bias\n");
        }
        std::printf("[calib] %s: accel=(%.4f %.4f %.4f) g gyro=(%.4f %.4f %.4f) dps\n",
                    trigger, g_bias.accel_g[0], g_bias.accel_g[1], g_bias.accel_g[2],
                    g_bias.gyro_dps[0], g_bias.gyro_dps[1], g_bias.gyro_dps[2]);
    } else {
        std::snprintf(g_status_text, sizeof(g_status_text), "%s:%s",
                      outcome.used_stored ? "stored" : "zero", statusName(status));
        g_status = g_status_text;
        std::printf("[calib] %s failed (%s): %s\n", trigger, statusName(status),
                    outcome.used_stored ? "using the stored calibration"
                                        : "recording without bias correction");
    }
    return g_status;
}

const Bias& current() { return g_bias; }
const char* status() { return g_status; }

#endif  // ESP_PLATFORM

}  // namespace calib
}  // namespace imu
